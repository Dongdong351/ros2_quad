#pragma once

#include <semaphore.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "quad_core/types.hpp"
#include "quad_policy/policy.hpp"

namespace quad_controller {

// The latest value from one writer thread to one reader thread (triple buffer). Never waits, never allocates.
template <class T> class LatestSlot {
 public:
  void write(const T& value) {
    buffers_[write_] = value;
    write_ = state_.exchange(write_ | kFresh, std::memory_order_acq_rel) & kIndex;
  }
  bool read(T& out) {   // false if nothing was written since the last read
    if (!(state_.load(std::memory_order_acquire) & kFresh)) return false;
    read_ = state_.exchange(read_, std::memory_order_acq_rel) & kIndex;
    out = buffers_[read_];
    return true;
  }
  void clear() {   // only while neither side runs
    write_ = 0;
    read_ = 1;
    state_.store(2);
  }

 private:
  static constexpr uint8_t kIndex = 3, kFresh = 4;
  std::array<T, 3> buffers_{};
  uint8_t write_{0}, read_{1};
  std::atomic<uint8_t> state_{2};   // index of the middle buffer, | kFresh when it holds an unread value
};

// Runs quad_policy::Policy for the control loop (DESIGN.md 12.2). submit() and take_result() are called from the
// real-time loop: they never wait, lock, allocate or throw. Requests and results are each a latest-value slot: a
// request that the thread has not picked up yet is replaced by a newer one, but its reset is kept.
// Inline runs the policy inside submit() (tests, deterministic replay; not timed, so update() reads no clock).
// Threaded: priority > 0 runs the thread SCHED_FIFO at that priority, else SCHED_OTHER; cpu >= 0 pins it to that core,
// else it may use the process's CPUs. If either cannot be set, the thread runs as with 0 and -1; see sched_error().
class PolicyRunner {
 public:
  enum class Mode { Inline, Threaded };
  // policy must not be null
  PolicyRunner(std::unique_ptr<quad_policy::Policy> policy, Mode mode, int priority = 0, int cpu = -1);
  ~PolicyRunner();
  PolicyRunner(const PolicyRunner&) = delete;
  PolicyRunner& operator=(const PolicyRunner&) = delete;

  // Clears both slots, the reset counters and the stats, then (Threaded) starts the thread. May throw
  // std::system_error if the thread cannot be created.
  void start();
  void stop();   // wakes and joins the thread; idempotent
  void submit(const quad_core::PolicyRequest& request);
  std::optional<quad_core::PolicyOutput> take_result();
  struct Stats { uint64_t count; double last_ms, max_ms; };   // steps since start(); ms only in Threaded
  Stats stats() const;
  int sched_error() const { return sched_error_.load(); }   // errno of the failed priority or cpu setting, else 0

 private:
  struct Pending { quad_core::PolicyRequest request; uint64_t resets{}; };   // resets: reset requests so far

  void loop();
  quad_core::PolicyOutput step(const Pending& pending);

  std::unique_ptr<quad_policy::Policy> policy_;
  Mode mode_;
  int priority_, cpu_;
  std::atomic<int> sched_error_{};
  LatestSlot<Pending> requests_;
  LatestSlot<quad_core::PolicyOutput> results_;
  uint64_t resets_submitted_{};   // the submitting thread's
  uint64_t resets_done_{};        // the stepping thread's: the policy was reset for this many reset requests
  sem_t wake_;
  std::atomic<bool> stopping_{};
  std::thread thread_;
  std::atomic<uint64_t> count_{};
  std::atomic<double> last_ms_{}, max_ms_{};
};

}  // namespace quad_controller
