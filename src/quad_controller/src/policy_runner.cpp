#include "quad_controller/policy_runner.hpp"

#include <pthread.h>
#include <sched.h>
#include <unistd.h>

#include <chrono>
#include <utility>

namespace quad_controller {

PolicyRunner::PolicyRunner(std::unique_ptr<quad_policy::Policy> policy, Mode mode, int priority, int cpu)
    : policy_(std::move(policy)), mode_(mode), priority_(priority), cpu_(cpu) {
  sem_init(&wake_, 0, 0);
}

PolicyRunner::~PolicyRunner() {
  stop();
  sem_destroy(&wake_);
}

void PolicyRunner::start() {
  stop();
  requests_.clear();
  results_.clear();
  resets_submitted_ = resets_done_ = 0;   // wake-ups left in wake_ find an empty slot
  count_.store(0);
  last_ms_.store(0);
  max_ms_.store(0);
  sched_error_.store(0);
  stopping_.store(false);
  if (mode_ == Mode::Threaded) thread_ = std::thread([this] { loop(); });
}

void PolicyRunner::stop() {
  if (!thread_.joinable()) return;
  stopping_.store(true);
  sem_post(&wake_);
  thread_.join();
}

void PolicyRunner::submit(const quad_core::PolicyRequest& request) {
  if (request.reset) ++resets_submitted_;
  const Pending pending{request, resets_submitted_};
  if (mode_ == Mode::Inline) {
    results_.write(step(pending));
    count_.store(count_.load() + 1);
    return;
  }
  requests_.write(pending);
  sem_post(&wake_);   // never blocks
}

std::optional<quad_core::PolicyOutput> PolicyRunner::take_result() {
  quad_core::PolicyOutput result;
  if (!results_.read(result)) return std::nullopt;
  return result;
}

PolicyRunner::Stats PolicyRunner::stats() const { return {count_.load(), last_ms_.load(), max_ms_.load()}; }

void PolicyRunner::loop() {
  // std::thread inherits its creator's scheduling and CPU set, and controller_manager calls on_activate (start) from
  // its real-time loop: an inference would then hold the loop's core at its priority. So the thread always sets both:
  // the configured priority and core (the robot: SCHED_FIFO below the loop on an isolated core), or SCHED_OTHER on
  // the process's CPUs, which needs no privilege and is also the fallback when the first fails.
  int error = 0;
  if (cpu_ >= 0) {
    cpu_set_t one;
    CPU_ZERO(&one);
    CPU_SET(cpu_, &one);
    error = pthread_setaffinity_np(pthread_self(), sizeof one, &one);
  }
  if (!error && priority_ > 0) {
    sched_param fifo{};
    fifo.sched_priority = priority_;
    error = pthread_setschedparam(pthread_self(), SCHED_FIFO, &fifo);
  }
  if (error || priority_ <= 0) {
    const sched_param normal{};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &normal);
  }
  cpu_set_t cpus;
  if ((error || cpu_ < 0) && sched_getaffinity(getpid(), sizeof cpus, &cpus) == 0)
    pthread_setaffinity_np(pthread_self(), sizeof cpus, &cpus);
  sched_error_.store(error);   // logged by the controller's diagnostics timer, not from the real-time loop
  Pending pending;
  while (true) {
    if (sem_wait(&wake_) != 0) continue;   // EINTR
    if (stopping_.load()) return;
    if (!requests_.read(pending)) continue;   // a wake-up for a request already taken
    const auto begin = std::chrono::steady_clock::now();
    const quad_core::PolicyOutput result = step(pending);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    last_ms_.store(ms);
    if (ms > max_ms_.load()) max_ms_.store(ms);
    count_.store(count_.load() + 1);   // stats before the result, so a taken result is already counted
    results_.write(result);
  }
}

// Policy::step never throws; a failure comes back as valid == false.
quad_core::PolicyOutput PolicyRunner::step(const Pending& pending) {
  const quad_core::PolicyRequest& r = pending.request;
  // A reset request replaced by a newer one before it was picked up still counts.
  if (pending.resets != resets_done_) {
    policy_->reset();
    resets_done_ = pending.resets;
  }
  quad_policy::Sample sample;
  for (int k = 0; k < 3; ++k) {
    sample.angular_velocity[k] = r.angular_velocity[k];
    sample.projected_gravity[k] = r.projected_gravity[k];
  }
  sample.velocity_command = r.velocity_command;
  sample.q = r.q;
  sample.dq = r.dq;
  const quad_policy::Result out = policy_->step(sample);
  return {r.tick, out.q_target, out.kp, out.kd, out.action_raw, out.valid};
}

}  // namespace quad_controller
