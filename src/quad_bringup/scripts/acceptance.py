#!/usr/bin/env python3
"""Simulation acceptance V-10..V-17 (docs/ACCEPTANCE.md 3.2), each number in its own fresh headless sim.launch.py.

ros2 run quad_bringup acceptance.py [--only V-11 [V-13 ...]] [--out results.json]

Writes {number: {pass, values, seconds}} and exits 1 if any criterion fails. A launch that exits or stops publishing
fails the criterion it was started for. V-12 is judged on V-10..V-16 and V-17 on V-11's runs, so asking for either
runs those too. Durations are sim time from message stamps; /cmd_vel times out on wall time, so it is sent at 10 Hz.
"""
import argparse
import contextlib
import json
import math
import os
import random
import signal
import subprocess
import tempfile
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from check_stand import STATE_NAMES, Failed, M, S, fail, nan_inf
from check_walk import CMD_PERIOD_S, KINDS, MAX_CMD, WalkCheck, yaw

# Criteria, word for word from ACCEPTANCE.md 3.2.
V10_ROUNDS = 10                 # V-10: 10 of 10 round trips, fault 0
V11_COMMANDS = [(0.2, 0.0, 0.0), (0.4, 0.0, 0.0), (-0.3, 0.0, 0.0), (0.0, 0.3, 0.0), (0.0, -0.3, 0.0),
                (0.0, 0.0, 0.4), (0.0, 0.0, -0.4), (0.3, 0.2, -0.3)]   # V-11, (vx, vy, wz)
V11_RUNS = 3                    # V-11
V11_HOLD_S = 10.0               # V-11: each 10 s
V11_MEAN_S = 6.0                # V-11: mean over the last 6 s
V11_ERROR_MAX = 0.10            # V-11: m/s and rad/s, every axis
V12_GRAVITY_Z_MAX = -0.9        # V-12: through V-10..V-16
V13_AFTER_S = 2.0               # V-13: 2 s after publishing stops
V13_SPEED_MAX = 0.05            # V-13: m/s
V14_TRIALS = 20                 # V-14: 20 of 20
V14_STAND_S = 4.0               # V-14: STAND within 4.0 s
V15_TRIALS = 5                  # V-15: 5 of 5
V15_ERROR_S = 0.1               # V-15: ERROR within 0.1 s
V16_S = 1800.0                  # V-16: 30 min
V16_INTERVAL_S = (2.0, 5.0)     # V-16: a random command every 2-5 s
V16_MEMORY_MIB = 10e6 / 2**20   # V-16: process memory growth 10 MB (10^6 bytes) = 9.54 MiB; rss_mb() reads MiB
V17_SPREAD_MAX = 0.03           # V-17: m/s between V-11's 3 runs
COMMAND_ZERO = 1e-6             # ACCEPTANCE 2.1 "명령 0"

# How the criteria are measured (not from ACCEPTANCE).
WALK_CMD = (0.3, 0.0, 0.0)      # the walk of V-10, V-14 and V-15
V11_ZERO_S = 2.0                # zero command before each V-11 command, so every run starts each one the same way
V13_COMMANDS = [(0.4, 0.0, 0.0), (0.0, 0.3, 0.0), (0.3, 0.2, -0.3)]
V13_MEAN_S = 1.0                # body speed = |mean body velocity| over 1 s from V13_AFTER_S: stepping in place sways
V14_WALK_S = 3.0                # walk before the STAND request in trial i: V14_WALK_S + i * V14_STEP_S
V14_STEP_S = 0.05               # 20 steps span 1 s, longer than one gait cycle
V16_SEED = 20261218
V16_RSS_EVERY_S = 60.0
JOINT_VELOCITY_LIMIT = (19.0, 14.5, 14.5)   # rad/s by KINDS, quad_core.yaml joint_velocity_limit (reported only)
STALE_S = 5.0                   # s without /quad_state that counts as a hung launch
LAUNCH = ["ros2", "launch", "quad_bringup", "sim.launch.py", "headless:=true"]
ORDER = ["V-10", "V-11", "V-12", "V-13", "V-14", "V-15", "V-16", "V-17"]


def time_mean(samples, start):
    """Time-weighted mean of (t, a, b, c) samples from sim time start to the last sample."""
    pairs = [(b[0] - a[0], a[1:]) for a, b in zip(samples, samples[1:]) if a[0] >= start]
    total = sum(dt for dt, _ in pairs)
    if not total > 0:
        fail(f"no /sim/odom samples after {start:.2f} s")
    return [sum(dt * v[k] for dt, v in pairs) / total for k in range(3)]


class Acceptance(WalkCheck):
    def __init__(self, launch):
        super().__init__()
        self.launch = launch
        self.vel = []                    # (sim time, vx, vy in the body frame, wz) since the last clear_log()
        self.now = 0.0                   # sim time of the newest /sim/odom
        self.last_cmd_sim = None         # self.now when the last /cmd_vel was published
        self.last_state_wall = None
        # Worst values of the whole launch; clear_log() folds the samples in before it drops them.
        self.gravity_z_max = -math.inf
        self.peak = [0.0, 0.0, 0.0]      # max |dq| by KINDS
        self.over = [0] * 12             # current run of samples over JOINT_VELOCITY_LIMIT, by joint
        self.longest_over = 0
        self.faults = set()
        self.node.create_timer(1.0, self.watchdog)

    def on_odom(self, msg):
        super().on_odom(msg)
        # The twist of /sim/odom is in the world frame: walking at vx 0.3 m/s, wz 0.4 rad/s it matched the
        # position derivative to 0.003 m/s, and read as body frame it was 0.6 m/s off (probe, 2026-12-18).
        self.now = self.stamp(msg)
        h, v = yaw(msg.pose.pose.orientation), msg.twist.twist.linear
        self.vel.append((self.now, math.cos(h) * v.x + math.sin(h) * v.y, -math.sin(h) * v.x + math.cos(h) * v.y,
                         msg.twist.twist.angular.z))

    def on_state(self, msg):
        super().on_state(msg)
        self.last_state_wall = time.monotonic()
        if msg.fault_code:
            self.faults.add(msg.fault_code)

    def watchdog(self):
        # An Exception, not fail(): rclpy's executor passes an Exception from a callback on out of spin_once, but a
        # SystemExit would leave its task half done.
        if self.launch.poll() is not None:
            raise RuntimeError(f"launch exited with code {self.launch.returncode}")
        if self.last_state_wall is not None and time.monotonic() - self.last_state_wall > STALE_S:
            raise RuntimeError(f"no /quad_state for {STALE_S} s: launch hung")

    def publish(self, cmd):
        super().publish(cmd)
        self.last_cmd_sim = self.now

    def clear_log(self):
        self.gravity_z_max = max([self.gravity_z_max, *map(nan_inf, self.imu)])
        for sample in self.joints:
            for i, (_, dq, _) in enumerate(sample):
                self.peak[i % 3] = max(self.peak[i % 3], nan_inf(abs(dq)))
                self.over[i] = self.over[i] + 1 if nan_inf(abs(dq)) > JOINT_VELOCITY_LIMIT[i % 3] else 0
                self.longest_over = max(self.longest_over, self.over[i])
        super().clear_log()
        self.vel = []

    def summary(self, log):
        self.clear_log()
        s = self.state
        return {"launch_log": log, "gravity_z_max": round(self.gravity_z_max, 4),
                "peak_dq": dict(zip(KINDS, (round(p, 2) for p in self.peak))),
                "longest_run_over_joint_velocity_limit": self.longest_over,
                "faults_seen": sorted(self.faults),
                "loop_overrun_count": s.loop_overrun_count if s else None,
                "policy_deadline_miss_count": s.policy_deadline_miss_count if s else None}

    def walk(self, label, via=S.STATE_STAND_UP):
        return self.go(M.MODE_WALK, f"{label} MODE_WALK", via, S.STATE_WALK, 60.0)

    def request_publishing(self, mode, label, target, timeout, cmd):
        """Request mode while publishing cmd at 10 Hz until target (or ERROR); fails unless target with fault 0."""
        self.clear_log()
        self.request(mode, label)
        start = time.monotonic()
        while not self.in_state(target, S.STATE_ERROR) and time.monotonic() - start < timeout:
            if time.monotonic() - self.last_cmd >= CMD_PERIOD_S:
                self.publish(cmd)
            rclpy.spin_once(self.node, timeout_sec=0.01)
        if not self.in_state(target) or self.faults:
            fail(f"{label}: state {STATE_NAMES.get(self.state.state)}, fault {self.state.fault_code} "
                 f"({self.state.last_stop_detail}) {timeout} s after the request")

    def gait_phase(self):
        """(phase 0..1, period s) of FL hip pitch at the newest joint sample: the time since it last rose through
        its mean, over the mean time between such rises, both from the last 2 s."""
        recent = [(t, s[1][0]) for t, s in zip(self.joint_stamps, self.joints) if t >= self.joint_stamps[-1] - 2.0]
        mean = sum(q for _, q in recent) / len(recent)
        rises = [b[0] for a, b in zip(recent, recent[1:]) if a[1] < mean <= b[1]]
        if len(rises) < 2:
            return None, None
        period = (rises[-1] - rises[0]) / (len(rises) - 1)
        return round((recent[-1][0] - rises[-1]) / period % 1.0, 3), round(period, 3)


def rss_mb(launch):
    """VmRSS in MiB of the launch's ros2_control_node: MuJoCo, ros2_control, quad_controller and its policy thread."""
    for pid in filter(str.isdigit, os.listdir("/proc")):
        try:
            if os.getpgid(int(pid)) != launch.pid:
                continue
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                if b"ros2_control_node" not in f.read().split(b"\0")[0]:
                    continue
            with open(f"/proc/{pid}/status") as f:
                return next(int(line.split()[1]) for line in f if line.startswith("VmRSS:")) / 1024
        except (OSError, StopIteration):
            continue
    fail("no ros2_control_node in the launch's process group")


def stop(launch):
    """SIGINT to the launch's process group, then SIGTERM, then SIGKILL; returns once no process of it is left."""
    for sig, wait in ((signal.SIGINT, 30.0), (signal.SIGTERM, 10.0), (signal.SIGKILL, 10.0)):
        try:
            os.killpg(launch.pid, sig)
        except ProcessLookupError:
            return
        end = time.monotonic() + wait
        while time.monotonic() < end:
            launch.poll()
            try:
                os.killpg(launch.pid, 0)
            except ProcessLookupError:
                return
            time.sleep(0.2)
    raise RuntimeError(f"launch process group {launch.pid} is still there after SIGKILL")


def v10(values, session):
    values["rounds"] = []
    for k in range(1, V10_ROUNDS + 1):
        with session(f"V-10-{k}") as c:
            seen = c.wait_passive(f"round {k} start")
            if seen != [S.STATE_INIT, S.STATE_PASSIVE]:
                fail(f"round {k}: {[STATE_NAMES.get(s) for s in seen]} at the start, expected INIT -> PASSIVE")
            seconds = [c.go(M.MODE_STAND, f"round {k} MODE_STAND", S.STATE_STAND_UP, S.STATE_STAND, 40.0),
                       c.walk(f"round {k}", S.STATE_ALIGN_JOIN)]
            c.hold_walk(f"round {k} walk", 5.0, WALK_CMD)
            seconds += [c.go(M.MODE_STAND, f"round {k} MODE_STAND", S.STATE_RETURN, S.STATE_STAND, 15.0),
                        c.go(M.MODE_PASSIVE, f"round {k} MODE_PASSIVE", S.STATE_SIT_DOWN, S.STATE_PASSIVE, 30.0)]
            if c.faults:
                fail(f"round {k}: faults {sorted(c.faults)}")
            values["rounds"].append({"stand_up_s": round(seconds[0], 2), "align_join_s": round(seconds[1], 2),
                                     "return_s": round(seconds[2], 2), "sit_down_s": round(seconds[3], 2)})
    values["passed_rounds"] = len(values["rounds"])
    return len(values["rounds"]) == V10_ROUNDS


def v11(values, session):
    means = values["means"] = []      # [run][command] = mean (vx, vy, wz) over the last 6 s
    with session("V-11") as c:
        c.wait_passive("start")
        c.walk("V-11")
        for r in range(1, V11_RUNS + 1):
            means.append([])
            for cmd in V11_COMMANDS:
                c.hold_walk(f"run {r} {cmd} zero", V11_ZERO_S, (0.0, 0.0, 0.0))
                c.hold_walk(f"run {r} {cmd}", V11_HOLD_S, cmd)
                end = c.vel[-1][0]
                if end - c.vel[0][0] < V11_HOLD_S - 0.5:
                    fail(f"run {r} {cmd}: only {end - c.vel[0][0]:.2f} s of sim time in {V11_HOLD_S} s")
                means[-1].append([round(m, 4) for m in time_mean(c.vel, end - V11_MEAN_S)])
    errors = [[max(abs(m - x) for m, x in zip(mean, cmd)) for mean, cmd in zip(run, V11_COMMANDS)] for run in means]
    worst = max((e, r + 1, V11_COMMANDS[i]) for r, run in enumerate(errors) for i, e in enumerate(run))
    values["worst_error"], values["worst_at"] = round(worst[0], 4), f"run {worst[1]} command {worst[2]}"
    return len(means) == V11_RUNS and all(len(run) == len(V11_COMMANDS) for run in means) and worst[0] <= V11_ERROR_MAX


def v13(values, session):
    trials = values["trials"] = []
    with session("V-13") as c:
        c.wait_passive("start")
        c.walk("V-13")
        for cmd in V13_COMMANDS:
            c.hold_walk(f"{cmd}", 5.0, cmd)
            stop = c.last_cmd_sim
            c.hold_walk(f"{cmd} stopped", V13_AFTER_S + V13_MEAN_S + 0.5, None)   # hold_walk: still WALK, fault 0
            after = [m for m in c.states if c.stamp(m) >= stop + V13_AFTER_S]
            window = [v for v in c.vel if v[0] <= stop + V13_AFTER_S + V13_MEAN_S]
            vx, vy, _ = time_mean(window, stop + V13_AFTER_S)
            trials.append({"command": cmd, "velocity_command_max_after_2s": max(abs(v) for m in after
                                                                                for v in m.velocity_command),
                           "body_speed": round(math.hypot(vx, vy), 4),
                           "body_speed_peak_in_window": round(max(math.hypot(v[1], v[2]) for v in window
                                                                  if v[0] >= stop + V13_AFTER_S), 4)})
    return len(trials) == len(V13_COMMANDS) and all(
        t["velocity_command_max_after_2s"] <= COMMAND_ZERO and t["body_speed"] <= V13_SPEED_MAX for t in trials)


def v14(values, session):
    trials = values["trials"] = []
    with session("V-14") as c:
        c.wait_passive("start")
        c.go(M.MODE_STAND, "MODE_STAND", S.STATE_STAND_UP, S.STATE_STAND, 40.0)
        for i in range(V14_TRIALS):
            c.walk(f"trial {i + 1}", S.STATE_ALIGN_JOIN)
            c.hold_walk(f"trial {i + 1}", V14_WALK_S + i * V14_STEP_S, WALK_CMD)
            phase, period = c.gait_phase()
            start = c.now
            c.request_publishing(M.MODE_STAND, f"trial {i + 1} MODE_STAND", S.STATE_STAND, 3 * V14_STAND_S, WALK_CMD)
            seen = list(dict.fromkeys(m.state for m in c.states))
            if seen not in ([S.STATE_WALK, S.STATE_RETURN, S.STATE_STAND], [S.STATE_RETURN, S.STATE_STAND]):
                fail(f"trial {i + 1}: states {[STATE_NAMES.get(s) for s in seen]}, expected WALK -> RETURN -> STAND")
            trials.append({"walk_s": round(V14_WALK_S + i * V14_STEP_S, 2), "phase": phase, "period_s": period,
                           "stand_s": round(c.stamp(c.state) - start, 3)})
    values["worst_stand_s"] = max(t["stand_s"] for t in trials)
    return len(trials) == V14_TRIALS and values["worst_stand_s"] <= V14_STAND_S


def v15(values, session):
    trials = values["trials"] = []
    with session("V-15") as c:
        c.wait_passive("start")
        c.walk("V-15")
        for i in range(1, V15_TRIALS + 1):
            c.hold_walk(f"trial {i}", 3.0, WALK_CMD)
            c.clear_log()
            start, wall = c.now, time.monotonic()
            c.request(M.MODE_DAMPING, f"trial {i} MODE_DAMPING")
            if c.wait_for(lambda: c.in_state(S.STATE_ERROR), 2.0) is None:
                fail(f"trial {i}: no ERROR within 2 s of MODE_DAMPING, state {STATE_NAMES.get(c.state.state)}")
            error_s, error_wall_s = c.stamp(c.state) - start, time.monotonic() - wall
            if c.state.fault_code != S.FAULT_OPERATOR_STOP:
                fail(f"trial {i}: fault {c.state.fault_code}, expected OPERATOR_STOP")
            clears = c.clear_to_passive(f"trial {i}")
            c.walk(f"trial {i} again")
            c.hold_walk(f"trial {i} walk again", 2.0, WALK_CMD)
            trials.append({"error_s": round(error_s, 3), "error_wall_s": round(error_wall_s, 3),
                           "clears_sent": clears})
    values["worst_error_s"] = max(t["error_s"] for t in trials)
    return len(trials) == V15_TRIALS and values["worst_error_s"] <= V15_ERROR_S


def v16(values, session):
    rng = random.Random(V16_SEED)
    values.update(seed=V16_SEED, commands=0)
    with session("V-16") as c:
        c.wait_passive("start")
        values["rss_passive_mb"] = round(rss_mb(c.launch), 2)
        c.walk("V-16")
        c.hold_walk("warm-up", 5.0, WALK_CMD)
        # Start value: RSS after the first 5 s of walking, so the one-time allocations of stand-up, join and the
        # first policy steps are not counted as growth during the 30 min. rss_passive_mb shows what they add.
        values["rss_start_mb"] = round(rss_mb(c.launch), 2)
        rss = values["rss_mb"] = [[0.0, values["rss_start_mb"]]]   # (sim s since start, MiB)
        start = c.now
        while c.now - start < V16_S:
            cmd = tuple(round(rng.uniform(-limit, limit), 3) for limit in MAX_CMD)
            c.hold_walk(f"command {values['commands'] + 1} {cmd}", rng.uniform(*V16_INTERVAL_S), cmd)
            values["commands"] += 1
            values["sim_s"] = round(c.now - start, 1)
            if c.now - start >= V16_RSS_EVERY_S * len(rss):
                rss.append([round(c.now - start, 1), round(rss_mb(c.launch), 2)])
        rss.append([round(c.now - start, 1), round(rss_mb(c.launch), 2)])
        values["policy_deadline_miss_count"] = c.state.policy_deadline_miss_count
        values["faults_seen"] = sorted(c.faults)
    values["rss_growth_mb"] = round(max(m for _, m in rss) - values["rss_start_mb"], 2)
    values["rss_growth_from_passive_mb"] = round(max(m for _, m in rss) - values["rss_passive_mb"], 2)
    return (values["sim_s"] >= V16_S and values["policy_deadline_miss_count"] == 0 and not values["faults_seen"]
            and values["rss_growth_mb"] <= V16_MEMORY_MIB)


TESTS = {"V-10": v10, "V-11": v11, "V-13": v13, "V-14": v14, "V-15": v15, "V-16": v16}


def run(number, test, log_dir):
    """Runs one criterion; returns ({pass, values, seconds}, interrupted)."""
    start, values, summaries = time.monotonic(), {}, []

    @contextlib.contextmanager
    def session(name):
        log = os.path.join(log_dir, f"{name}.log")
        print(f"{name}: launch, output in {log}", flush=True)
        with open(log, "w") as out:
            launch = subprocess.Popen(LAUNCH, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
            check = None
            try:
                check = Acceptance(launch)
                yield check
            finally:
                try:
                    if check is not None:
                        summaries.append(check.summary(log))
                        check.node.destroy_node()
                finally:
                    stop(launch)

    passed, interrupted = False, False
    try:
        passed = test(values, session)
    except Failed as e:
        values["error"] = e.reason
    except KeyboardInterrupt:
        values["error"], interrupted = "interrupted", True
    except Exception as e:   # a bug here fails the criterion too, with its reason
        values["error"] = f"{type(e).__name__}: {e}"
    values["launches"] = summaries
    for key in ("loop_overrun_count", "policy_deadline_miss_count", "longest_run_over_joint_velocity_limit"):
        values.setdefault(key, max((s[key] or 0 for s in summaries), default=None))
    values["gravity_z_max"] = max((s["gravity_z_max"] for s in summaries), default=None)
    values["peak_dq"] = {k: max(s["peak_dq"][k] for s in summaries) for k in KINDS} if summaries else None
    return {"pass": bool(passed) and "error" not in values, "values": values,
            "seconds": round(time.monotonic() - start, 1)}, interrupted


def v12(results):
    numbers = ["V-10", "V-11", "V-13", "V-14", "V-15", "V-16"]
    values = {"gravity_z_max": {n: results[n]["values"]["gravity_z_max"] for n in numbers}}
    ended = {n: results[n]["values"]["error"] for n in numbers if "error" in results[n]["values"]}
    if ended:
        values["error"] = f"not watched to the end: {ended}"
    worst = [g for g in values["gravity_z_max"].values() if g is not None]
    return {"pass": not ended and len(worst) == len(numbers) and max(worst) < V12_GRAVITY_Z_MAX, "values": values,
            "seconds": 0.0}


def v17(results):
    means = results["V-11"]["values"].get("means", [])
    if len(means) != V11_RUNS or any(len(run) != len(V11_COMMANDS) for run in means):
        return {"pass": False, "values": {"error": "V-11 did not finish its runs"}, "seconds": 0.0}
    spread = [[round(max(run[i][k] for run in means) - min(run[i][k] for run in means), 4) for k in range(3)]
              for i in range(len(V11_COMMANDS))]
    # The criterion is in m/s: vx and vy are judged, the wz spread (rad/s) is recorded.
    worst = max(max(s[0], s[1]) for s in spread)
    return {"pass": worst <= V17_SPREAD_MAX, "values": {"spread_vx_vy_wz": spread, "worst_m_s": worst,
                                                        "worst_wz_rad_s": max(s[2] for s in spread)},
            "seconds": 0.0}


def show(number, result):
    # default: rosidl message arrays hold numpy floats.
    print(f"{number} {'PASS' if result['pass'] else 'FAIL'} ({result['seconds']} s): "
          f"{json.dumps(result['values'], default=float)}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--only", nargs="+", choices=ORDER, default=ORDER)
    parser.add_argument("--out", help="JSON file for the results")
    args = parser.parse_args()
    needed = set(args.only)
    if "V-12" in needed:
        needed |= set(TESTS)
    if "V-17" in needed:
        needed.add("V-11")

    # Ctrl+C and SIGTERM raise KeyboardInterrupt, so the running launch is stopped and the results are written.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    log_dir = tempfile.mkdtemp(prefix="acceptance-")
    results = {}
    try:
        for number, test in TESTS.items():
            if number in needed:
                results[number], interrupted = run(number, test, log_dir)
                show(number, results[number])
                if interrupted:
                    break
        if "V-12" in needed and all(n in results for n in TESTS):
            results["V-12"] = v12(results)
        if "V-17" in needed and "V-11" in results:
            results["V-17"] = v17(results)
    finally:
        rclpy.try_shutdown()
        results = {n: results[n] for n in ORDER if n in results}
        if args.out:
            with open(args.out, "w") as f:
                json.dump(results, f, indent=1, default=float)
    for number in ("V-12", "V-17"):
        if number in results:
            show(number, results[number])
    missing = needed - set(results)
    print(f"{sum(r['pass'] for r in results.values())} of {len(results)} pass"
          + (f"; not run: {sorted(missing)}" if missing else ""), flush=True)
    raise SystemExit(0 if results and not missing and all(r["pass"] for r in results.values()) else 1)


if __name__ == "__main__":
    main()
