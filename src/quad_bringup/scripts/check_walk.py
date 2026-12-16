#!/usr/bin/env python3
"""Walk a running quad simulation (sim.launch.py with policy_package): stand up into WALK, hold with a zero command,
walk forward at 0.3 m/s, walk at the largest combined command, stop, return to STAND, walk again starting with a
combined command and ask for STAND without stopping, walk again at once from that STAND with the combined command,
stand, and sit down.

Prints one line per step with the measured numbers, then OK. Exits 1 with the reason on the first failure.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from check_stand import STATE_NAMES, Check, M, S, fail, nan_inf

GRAVITY_Z_MAX = -0.9
VX = 0.3               # m/s, forward command of step 3
MIN_FORWARD_M = 1.5    # along the heading at the start of step 3
MIN_RATE = 20          # messages per second on each topic, as check_stand.py (100 in 5 s)
CMD_PERIOD_S = 0.1     # /cmd_vel at 10 Hz
# s (sim) from MODE_STAND at VX to STAND: slowing down 0.3 / (0.66 * 2) = 0.23 + walk_settle_s 0.5 + return_s 2.0
# = 2.73 s, plus margin.
STOP_LIMIT_S = 4.0
MAX_CMD = (0.4, 0.4, 0.5235987756)   # vx, vy m/s, wz rad/s: the command limits (quad_core.yaml, policy spec)
ENTRY_CMD = (0.3, 0.2, 0.4)           # sent from MODE_WALK on, so the walk starts with it (tripped the one-tick knee rule)
KINDS = ("hip_roll", "hip_pitch", "knee_pitch")
# States from MODE_WALK to WALK, in this order. With the goal WALK, STAND lasts one tick (2 ms) and /quad_state at
# 50 Hz almost never shows it, so it is allowed in its place but not required; quad_core's tests cover Stand -> AlignJoin.
WALK_ORDER = [S.STATE_PASSIVE, S.STATE_STAND_UP, S.STATE_STAND, S.STATE_ALIGN_JOIN, S.STATE_WALK]


def yaw(o):
    return math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))


class WalkCheck(Check):
    def __init__(self):
        super().__init__("check_walk")
        self.poses = []  # (sim time, pose) from /sim/odom since the last clear_log()
        self.received = []  # wall time each message in self.states arrived
        self.last_cmd = None  # wall time of the last /cmd_vel published
        self.node.create_subscription(Odometry, "/sim/odom", lambda m: self.poses.append((self.stamp(m), m.pose.pose)), 50)
        self.cmd = self.node.create_publisher(Twist, "/cmd_vel", 10)

    def on_state(self, msg):
        super().on_state(msg)
        self.received.append(time.monotonic())

    def clear_log(self):
        super().clear_log()
        self.poses, self.received = [], []

    def step1(self):
        if self.wait_for(lambda: self.state is not None, 10.0) is None:
            fail("1: no /quad_state within 10 s")
        if self.state.state != S.STATE_PASSIVE or self.state.fault_code != 0:
            fail(f"1: state {STATE_NAMES.get(self.state.state)}, fault {self.state.fault_code}, expected PASSIVE and 0")
        if self.wait_for(lambda: self.cmd.get_subscription_count() > 0, 5.0) is None:
            fail("1: nobody subscribes to /cmd_vel within 5 s")
        seconds = self.go(M.MODE_WALK, "1 MODE_WALK", S.STATE_STAND_UP, S.STATE_WALK, 60.0)
        seen = [m.state for m in self.states]
        if any(s not in WALK_ORDER for s in seen) or any(
                WALK_ORDER.index(a) > WALK_ORDER.index(b) for a, b in zip(seen, seen[1:])):
            fail(f"1: states out of order: {[STATE_NAMES.get(s) for s in dict.fromkeys(seen)]}")
        if S.STATE_ALIGN_JOIN not in seen:
            fail("1: reached WALK without passing ALIGN_JOIN")
        print(f"1 OK: {' -> '.join(STATE_NAMES[s] for s in dict.fromkeys(seen))} in {seconds:.2f} s (sim)", flush=True)

    def publish(self, cmd):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, cmd)
        self.cmd.publish(msg)
        self.last_cmd = time.monotonic()

    def hold_walk(self, label, seconds, cmd):
        """For seconds, publish /cmd_vel (vx, vy, wz) = cmd at 10 Hz (nothing if cmd is None). Fails when a /quad_state
        is not WALK or has a fault, when a gravity z is not below GRAVITY_Z_MAX, or on too few messages."""
        self.clear_log()
        start = time.monotonic()
        sent = 0
        while time.monotonic() - start < seconds:
            if cmd is not None and time.monotonic() - start >= sent * CMD_PERIOD_S:
                self.publish(cmd)
                sent += 1
            rclpy.spin_once(self.node, timeout_sec=0.01)
            bad = next((m for m in self.states if m.state != S.STATE_WALK or m.fault_code != 0), None)
            if bad:
                fail(f"{label}: left WALK: state {STATE_NAMES.get(bad.state)}, fault {bad.fault_code} "
                     f"({bad.last_stop_detail})")
        counts = {"/quad_state": len(self.states), "/joint_states": len(self.joints), "/imu/data": len(self.imu),
                  "/sim/odom": len(self.poses)}
        if min(counts.values()) < MIN_RATE * seconds:
            fail(f"{label}: too few messages in {seconds} s: {counts}")
        if any(not z < GRAVITY_Z_MAX for z in self.imu):
            fail(f"{label}: gravity z not always below {GRAVITY_Z_MAX} (max {max(map(nan_inf, self.imu)):.4f}, "
                 "NaN fails too)")
        return sent

    def combined(self, label, seconds, cmd):
        """hold_walk with cmd, which velocity_command must reach on all three axes; prints the peak joint speeds."""
        sent = self.hold_walk(label, seconds, cmd)
        reached = next((m for m in self.states if all(abs(v - c) <= 1e-4 for v, c in zip(m.velocity_command, cmd))),
                       None)
        if reached is None:
            fail(f"{label}: velocity_command never reached {cmd} (last {list(self.states[-1].velocity_command)})")
        peak = [max(abs(sample[i][1]) for sample in self.joints for i in range(k, 12, 3)) for k in range(3)]
        print(f"{label} OK: WALK {seconds} s with /cmd_vel {cmd} ({sent} sent), reached after "
              f"{self.stamp(reached) - self.stamp(self.states[0]):.2f} s, fault 0, gravity z max {max(self.imu):.4f}, "
              f"peak |dq| {'/'.join(KINDS)} {peak[0]:.1f}/{peak[1]:.1f}/{peak[2]:.1f} rad/s", flush=True)

    def step2(self):
        sent = self.hold_walk("2", 3.0, (0.0, 0.0, 0.0))
        vx = max(abs(m.velocity_command[0]) for m in self.states)
        print(f"2 OK: WALK 3 s with /cmd_vel 0 ({sent} sent), fault 0, gravity z max {max(self.imu):.4f}, "
              f"|velocity_command x| max {vx:.3f}, base z {min(self.odom):.3f}-{max(self.odom):.3f} m", flush=True)

    def step3(self):
        sent = self.hold_walk("3", 10.0, (VX, 0.0, 0.0))
        reached = next((m for m in self.states if abs(m.velocity_command[0] - VX) <= 1e-4), None)
        if reached is None:
            fail(f"3: velocity_command x never reached {VX} (max {max(m.velocity_command[0] for m in self.states):.4f})")
        position = [(p.position.x, p.position.y, p.position.z) for _, p in self.poses]
        if not all(math.isfinite(v) for xyz in position for v in xyz):
            fail("3: /sim/odom position is not finite")
        (t0, p0), (t1, p1) = self.poses[0], self.poses[-1]
        heading = yaw(p0.orientation)
        dx, dy = p1.position.x - p0.position.x, p1.position.y - p0.position.y
        forward = dx * math.cos(heading) + dy * math.sin(heading)
        lateral = -dx * math.sin(heading) + dy * math.cos(heading)
        turn = math.degrees(math.remainder(yaw(p1.orientation) - heading, 2 * math.pi))
        numbers = (f"WALK 10 s with /cmd_vel x {VX} ({sent} sent), velocity_command x {VX} after "
                   f"{self.stamp(reached) - self.stamp(self.states[0]):.2f} s, forward {forward:.3f} m in "
                   f"{t1 - t0:.2f} s (mean {forward / (t1 - t0):.3f} m/s), lateral {lateral:+.3f} m, yaw {turn:+.1f} "
                   f"deg, gravity z max {max(self.imu):.4f}, base z {min(self.odom):.3f}-{max(self.odom):.3f} m")
        if not forward >= MIN_FORWARD_M:
            fail(f"3: forward {forward:.3f} m < {MIN_FORWARD_M} m; {numbers}")
        print(f"3 OK: {numbers}", flush=True)

    def step4(self):
        self.hold_walk("4", 1.0, (0.0, 0.0, 0.0))   # from a zero command
        self.combined("4", 5.0, MAX_CMD)

    def step5(self):
        self.hold_walk("5", 2.0, None)
        # Only /quad_state that arrived after the last /cmd_vel was published counts.
        fresh = [m for m, t in zip(self.states, self.received) if t > self.last_cmd]
        if not fresh:
            fail("5: no /quad_state arrived after the last /cmd_vel")
        vx = fresh[-1].velocity_command[0]
        if vx != 0.0:
            fail(f"5: velocity_command x {vx:.4f} 2 s after the last /cmd_vel, expected 0")
        zero = next(m for m in fresh if m.velocity_command[0] == 0.0)
        print(f"5 OK: velocity_command x 0 at {self.stamp(zero) - self.stamp(self.states[0]):.2f} s (sim) after the "
              f"stop, still WALK, gravity z max {max(self.imu):.4f}", flush=True)

    def step6(self):
        seconds = self.go(M.MODE_STAND, "6 MODE_STAND", S.STATE_RETURN, S.STATE_STAND, 10.0)
        print(f"6 OK: RETURN -> STAND in {seconds:.2f} s (sim)", flush=True)

    def walk_with_entry_cmd(self, label):
        """MODE_WALK from STAND with ENTRY_CMD on /cmd_vel from the request on, then 3 s at it."""
        self.clear_log()
        self.request(M.MODE_WALK, f"{label} MODE_WALK")
        start = time.monotonic()
        while not self.in_state(S.STATE_WALK, S.STATE_ERROR) and time.monotonic() - start < 30.0:
            if time.monotonic() - self.last_cmd >= CMD_PERIOD_S:
                self.publish(ENTRY_CMD)
            rclpy.spin_once(self.node, timeout_sec=0.01)
        if not self.in_state(S.STATE_WALK) or S.STATE_ALIGN_JOIN not in [m.state for m in self.states]:
            fail(f"{label}: no ALIGN_JOIN -> WALK within 30 s, state {STATE_NAMES.get(self.state.state)}, fault "
                 f"{self.state.fault_code} ({self.state.last_stop_detail})")
        self.combined(label, 3.0, ENTRY_CMD)

    def step7(self):
        """WALK again with ENTRY_CMD, then MODE_STAND while walking at VX, with /cmd_vel still coming: WALK slows to
        a stop, then RETURN -> STAND."""
        self.walk_with_entry_cmd("7a")
        self.hold_walk("7", 3.0, (VX, 0.0, 0.0))
        if abs(self.states[-1].velocity_command[0] - VX) > 1e-4:
            fail(f"7: velocity_command x {self.states[-1].velocity_command[0]:.4f} before MODE_STAND, expected {VX}")
        self.clear_log()
        self.request(M.MODE_STAND, "7 MODE_STAND")
        start = time.monotonic()
        sent = 0
        while not self.in_state(S.STATE_STAND, S.STATE_ERROR) and time.monotonic() - start < 3 * STOP_LIMIT_S:
            if time.monotonic() - start >= sent * CMD_PERIOD_S:
                msg = Twist()
                msg.linear.x = VX
                self.cmd.publish(msg)
                sent += 1
            rclpy.spin_once(self.node, timeout_sec=0.01)
        seen = list(dict.fromkeys(m.state for m in self.states))
        bad = next((m for m in self.states if m.fault_code != 0), None)
        if bad or not self.in_state(S.STATE_STAND):
            m = bad or self.state
            fail(f"7: state {STATE_NAMES.get(m.state)}, fault {m.fault_code} ({m.last_stop_detail}), states "
                 f"{[STATE_NAMES.get(s) for s in seen]}")
        if seen not in ([S.STATE_WALK, S.STATE_RETURN, S.STATE_STAND], [S.STATE_RETURN, S.STATE_STAND]):
            fail(f"7: states {[STATE_NAMES.get(s) for s in seen]}, expected WALK -> RETURN -> STAND")
        if any(not z < GRAVITY_Z_MAX for z in self.imu):
            fail(f"7: gravity z not always below {GRAVITY_Z_MAX} (max {max(map(nan_inf, self.imu)):.4f}, NaN fails too)")
        first = self.stamp(self.states[0])
        returned = self.stamp(next(m for m in self.states if m.state == S.STATE_RETURN)) - first
        seconds = self.stamp(self.state) - first
        if not seconds <= STOP_LIMIT_S:
            fail(f"7: STAND {seconds:.2f} s (sim) after MODE_STAND, limit {STOP_LIMIT_S} s")
        print(f"7 OK: MODE_STAND at {VX} m/s ({sent} /cmd_vel sent after it): WALK -> RETURN after {returned:.2f} s, "
              f"STAND after {seconds:.2f} s (sim), fault 0, gravity z max {max(self.imu):.4f}", flush=True)
        # Right after RETURN the legs still move; this entry once tripped the single-tick knee limit 6/6.
        self.walk_with_entry_cmd("7b")
        seconds = self.go(M.MODE_STAND, "7b MODE_STAND", S.STATE_RETURN, S.STATE_STAND, 10.0)
        print(f"7b OK: RETURN -> STAND in {seconds:.2f} s (sim)", flush=True)

    def step8(self):
        seconds = self.go(M.MODE_PASSIVE, "8 MODE_PASSIVE", S.STATE_SIT_DOWN, S.STATE_PASSIVE, 30.0)
        print(f"8 OK: SIT_DOWN -> PASSIVE in {seconds:.2f} s (sim)", flush=True)

    def step9(self):
        print(f"9: policy_deadline_miss_count {self.state.policy_deadline_miss_count}, loop_overrun_count "
              f"{self.state.loop_overrun_count}", flush=True)


def main():
    rclpy.init()
    check = WalkCheck()
    check.step1()
    check.step2()
    check.step3()
    check.step4()
    check.step5()
    check.step6()
    check.step7()
    check.step8()
    check.step9()
    print("OK", flush=True)


if __name__ == "__main__":
    main()
