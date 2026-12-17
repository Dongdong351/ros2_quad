#!/usr/bin/env python3
"""Stand up, hold, soft-stop, clear and sit down a running quad simulation (sim.launch.py).

Prints one line per step with the measured numbers, then OK. Exits 1 with the reason on the first failure.
Step 2 also prints the stand-up end error |q - q_stand| (W-16, measured for stand_error_max).
"""
import math
import time

import rclpy
from quad_msgs.msg import QuadDebug, QuadState
from nav_msgs.msg import Odometry
from quad_msgs.srv import SetLocomotionMode
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

S = QuadState
M = SetLocomotionMode.Request
STATE_NAMES = {S.STATE_PASSIVE: "PASSIVE", S.STATE_STAND_UP: "STAND_UP", S.STATE_STAND: "STAND",
               S.STATE_ALIGN_JOIN: "ALIGN_JOIN", S.STATE_WALK: "WALK", S.STATE_RETURN: "RETURN",
               S.STATE_SIT_DOWN: "SIT_DOWN", S.STATE_ERROR: "ERROR", S.STATE_INIT: "INIT"}
JOINTS = [f"{leg}_{j}" for leg in ("FL", "FR", "RL", "RR") for j in ("hip_roll", "hip_pitch", "knee_pitch")]
# Stand pose of FL and its mirror images: FR (-,-,-), RL (-,+,+), RR (+,-,-).
FL_STAND = (-0.036518, -0.594442, 0.371573)
SIGNS = ((1, 1, 1), (-1, -1, -1), (-1, 1, 1), (1, -1, -1))
STAND_POSE = [s * q for leg in SIGNS for s, q in zip(leg, FL_STAND)]
DROOP_TOL = 0.05      # rad, |q - (q_stand - tau/kp)|: the error left after the static droop tau/kp
# rad, |q - q_stand|. The droop-corrected error cannot see a wrong pose (tau comes from the same q), so this and the
# base height are the pose checks. Basis: hip roll droop settles at 0.120 rad after a 60 s hold (wsl-results.md), + 0.03.
ABS_TOL = 0.15
BASE_Z = (0.37, 0.42)  # m, /sim/odom base height in Stand (measured 0.391-0.395)
MIN_STATES = 100       # /quad_state messages in the 5 s window (published at 50 Hz)
GRAVITY_Z_MAX = -0.97
SERVICE_TIMEOUT_S = 5.0


class Failed(SystemExit):
    """Exit code 1 for these scripts; acceptance.py catches it and goes on with the next criterion."""
    def __init__(self, reason):
        super().__init__(1)
        self.reason = reason


def fail(reason):
    print(f"FAIL: {reason}", flush=True)
    raise Failed(reason)


def nan_inf(v):
    return math.inf if math.isnan(v) else v


def gravity_z(q):
    """z of the gravity direction in the body frame, from a body-to-world quaternion."""
    n2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
    return -(1 - 2 * (q.x * q.x + q.y * q.y) / n2) if n2 > 0 else math.nan


class Check:
    def __init__(self, name="check_stand"):
        self.node = rclpy.create_node(name)
        self.state = None            # last QuadState
        self.states = []             # every QuadState since the last clear_log()
        self.joints = []             # (q, dq, tau) in JOINTS order, since the last clear_log()
        self.joint_stamps = []       # sim time of each sample in self.joints
        self.imu = []                # gravity z, since the last clear_log()
        self.odom = []               # base height, since the last clear_log()
        self.debug = None            # last QuadDebug since the last clear_log()
        n = self.node
        n.create_subscription(QuadState, "/quad_state", self.on_state, 50)
        n.create_subscription(JointState, "/joint_states", self.on_joints, 50)
        n.create_subscription(Imu, "/imu/data", lambda m: self.imu.append(gravity_z(m.orientation)), 50)
        n.create_subscription(Odometry, "/sim/odom", lambda m: self.odom.append(m.pose.pose.position.z), 50)
        n.create_subscription(QuadDebug, "/quad_debug", lambda m: setattr(self, "debug", m), 10)
        self.client = n.create_client(SetLocomotionMode, "/set_locomotion_mode")

    def on_state(self, msg):
        self.state = msg
        self.states.append(msg)

    def on_joints(self, msg):
        index = {name: i for i, name in enumerate(msg.name)}
        if all(j in index for j in JOINTS) and len(msg.effort) == len(msg.name):
            self.joints.append([(msg.position[index[j]], msg.velocity[index[j]], msg.effort[index[j]]) for j in JOINTS])
            self.joint_stamps.append(self.stamp(msg))

    def clear_log(self):
        self.states, self.joints, self.joint_stamps, self.imu, self.odom = [], [], [], [], []
        self.debug = None

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def wait_for(self, predicate, timeout):
        """Spin until predicate() is true; returns the elapsed wall time, or None after timeout."""
        start = time.monotonic()
        while time.monotonic() - start < timeout:
            if predicate():
                return time.monotonic() - start
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return time.monotonic() - start if predicate() else None

    def request(self, mode, name):
        if not self.client.wait_for_service(timeout_sec=SERVICE_TIMEOUT_S):
            fail(f"/set_locomotion_mode not available after {SERVICE_TIMEOUT_S} s")
        future = self.client.call_async(M(mode=mode))
        if self.wait_for(future.done, SERVICE_TIMEOUT_S) is None:
            fail(f"{name}: no reply from /set_locomotion_mode within {SERVICE_TIMEOUT_S} s")
        reply = future.result()
        if not reply.accepted:
            fail(f"{name} refused: {reply.message}")

    def in_state(self, *states):
        return self.state is not None and self.state.state in states

    def stamp(self, msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def go(self, mode, name, via, target, timeout):
        """Request mode and wait for target, which must come after via. Returns the sim seconds from the
        request's first visible effect (the first message in via) to target."""
        self.clear_log()
        self.request(mode, name)
        if self.wait_for(lambda: self.in_state(target, S.STATE_ERROR), timeout) is None:
            fail(f"{name}: no {STATE_NAMES[target]} within {timeout} s, state "
                 f"{STATE_NAMES.get(self.state.state)}")
        seen = [m.state for m in self.states]
        if self.state.state != target or self.state.fault_code != 0:
            fail(f"{name}: state {STATE_NAMES.get(self.state.state)}, fault {self.state.fault_code}"
                 f" ({self.state.last_stop_detail})")
        if via not in seen or seen.index(via) > seen.index(target):
            fail(f"{name}: reached {STATE_NAMES[target]} without passing {STATE_NAMES[via]}")
        first = next(m for m in self.states if m.state == via)
        return self.stamp(self.state) - self.stamp(first)

    def wait_passive(self, label, timeout=60.0):
        """Wait for PASSIVE with fault 0, through INIT after a start or a clear. Returns the states seen on the way
        (since the last clear_log()), in order."""
        if self.wait_for(lambda: self.in_state(S.STATE_PASSIVE), timeout) is None:
            fail(f"{label}: no PASSIVE within {timeout} s, state "
                 f"{STATE_NAMES.get(self.state.state) if self.state else 'none (no /quad_state)'}")
        if self.state.fault_code != 0:
            fail(f"{label}: PASSIVE with fault {self.state.fault_code}")
        return list(dict.fromkeys(m.state for m in self.states))

    def step1(self):
        seen = self.wait_passive("1")
        if seen not in ([S.STATE_PASSIVE], [S.STATE_INIT, S.STATE_PASSIVE]):
            fail(f"1: states {[STATE_NAMES.get(s) for s in seen]}, expected (INIT ->) PASSIVE")
        print(f"1 OK: {' -> '.join(STATE_NAMES[s] for s in seen)}, fault 0", flush=True)

    def stand_up_error(self):
        """Max |q - q_stand| over the joint samples between the last STAND_UP and the first STAND /quad_state (W-16).
        /quad_state comes every 10 ticks, so this 20 ms window holds the tick that judges the last stand-up tick."""
        end = next(m for m in self.states if m.state == S.STATE_STAND)
        start = max((m for m in self.states if m.state == S.STATE_STAND_UP), key=self.stamp)
        window = [q for q, t in zip(self.joints, self.joint_stamps) if self.stamp(start) < t <= self.stamp(end)]
        if not window:
            fail("no /joint_states between the last STAND_UP and the first STAND")
        errors = [max(nan_inf(abs(sample[i][0] - STAND_POSE[i])) for sample in window) for i in range(12)]
        return max(errors), JOINTS[errors.index(max(errors))], len(window)

    def step2(self, label):
        seconds = self.go(M.MODE_STAND, f"{label} MODE_STAND", S.STATE_STAND_UP, S.STATE_STAND, 40.0)
        error, joint, n = self.stand_up_error()
        print(f"{label} OK: STAND_UP -> STAND in {seconds:.2f} s (sim); stand-up end |q-q_stand| max {error:.4f} rad "
              f"({joint}, {n} samples)", flush=True)

    def step3(self):
        self.clear_log()
        # PUB-08, only here: /tf comes at the /joint_states rate.
        tf, description = set(), []
        subs = [self.node.create_subscription(TFMessage, "/tf", lambda m: tf.update(
                    t.child_frame_id for t in m.transforms), 50),
                self.node.create_subscription(String, "/robot_description", lambda m: description.append(m.data),
                                              QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))]
        start = time.monotonic()
        while time.monotonic() - start < 5.0:
            self.spin_for(0.05)
            bad = next((m for m in self.states if m.state != S.STATE_STAND or m.fault_code != 0), None)
            if bad:
                fail(f"3: left STAND: state {STATE_NAMES.get(bad.state)}, fault {bad.fault_code} ({bad.last_stop_detail})")
        counts = {"/quad_state": len(self.states), "/joint_states": len(self.joints), "/imu/data": len(self.imu),
                  "/sim/odom": len(self.odom)}
        for sub in subs:
            self.node.destroy_subscription(sub)
        if len(tf) < 12 or not description or "<robot" not in description[0]:
            fail(f"3: /tf child frames {sorted(tf)} (12 joints expected), /robot_description "
                 f"{'received' if description else 'none'}")
        if self.debug is not None and not all(k > 0 for k in self.debug.kd):
            fail(f"3: /quad_debug kd {list(self.debug.kd)} in STAND, expected all > 0")
        if min(counts.values()) < MIN_STATES or self.debug is None:
            fail(f"3: too few messages in 5 s: {counts}, /quad_debug {'yes' if self.debug else 'none'}")
        target_err = max(abs(t - s) for t, s in zip(self.debug.q_target, STAND_POSE))
        if not target_err <= 1e-5:
            fail(f"3: /quad_debug q_target differs from the stand pose by {target_err:.6f} rad")
        kp = self.debug.kp
        abs_err = [0.0] * 12
        droop_err = [0.0] * 12
        for sample in self.joints:
            for i, (q, _, tau) in enumerate(sample):
                # NaN counts as infinitely wrong (max() would skip it).
                abs_err[i] = max(abs_err[i], nan_inf(abs(q - STAND_POSE[i])))
                droop_err[i] = max(droop_err[i], nan_inf(abs(q - (STAND_POSE[i] - tau / kp[i]))))
        last = self.joints[-1]
        tau_by_type = [max(abs(last[leg * 3 + j][2]) for leg in range(4)) for j in range(3)]
        z_lo, z_hi = min(map(nan_inf, self.odom)), max(map(nan_inf, self.odom))
        print(f"3 OK: STAND 5 s, {len(self.joints)} joint samples; max |q-q_stand| {max(abs_err):.3f} rad "
              f"({JOINTS[abs_err.index(max(abs_err))]}), max |q-(q_stand-tau/kp)| {max(droop_err):.3f} rad "
              f"({JOINTS[droop_err.index(max(droop_err))]}), |tau| roll/pitch/knee "
              f"{tau_by_type[0]:.1f}/{tau_by_type[1]:.1f}/{tau_by_type[2]:.1f} N·m, base z {z_lo:.3f}-{z_hi:.3f} m, "
              f"gravity z max {max(self.imu):.4f}; /tf {len(tf)} joint frames, /robot_description received", flush=True)
        if max(droop_err) > DROOP_TOL:
            fail(f"3: {JOINTS[droop_err.index(max(droop_err))]} |q-(q_stand-tau/kp)| {max(droop_err):.3f} > {DROOP_TOL}")
        if max(abs_err) > ABS_TOL:
            fail(f"3: {JOINTS[abs_err.index(max(abs_err))]} |q-q_stand| {max(abs_err):.3f} > {ABS_TOL}")
        if any(not BASE_Z[0] <= z <= BASE_Z[1] for z in self.odom):
            fail(f"3: base height {z_lo:.3f}-{z_hi:.3f} m outside {BASE_Z[0]}-{BASE_Z[1]} m")
        if any(not z < GRAVITY_Z_MAX for z in self.imu):
            fail(f"3: gravity z not always below {GRAVITY_Z_MAX} (max {max(self.imu):.4f}, NaN fails too)")

    def step4(self):
        self.clear_log()
        start = time.monotonic()
        self.request(M.MODE_DAMPING, "4 MODE_DAMPING")
        self.wait_for(lambda: self.in_state(S.STATE_ERROR), 1.0 - (time.monotonic() - start))
        if not self.in_state(S.STATE_ERROR) or time.monotonic() - start > 1.0:
            fail(f"4: no ERROR within 1 s of MODE_DAMPING, state {STATE_NAMES.get(self.state.state)}")
        if self.state.fault_code != S.FAULT_OPERATOR_STOP:
            fail(f"4: fault {self.state.fault_code}, expected {S.FAULT_OPERATOR_STOP}")
        print(f"4 OK: ERROR, fault 12, {time.monotonic() - start:.3f} s after the request", flush=True)

    def step5(self):
        self.spin_for(3.0)
        peak = max((abs(dq) for sample in self.joints for _, dq, _ in sample), default=math.nan)
        still = max((abs(dq) for _, dq, _ in self.joints[-1]), default=math.nan)
        sent = self.clear_to_passive("5")
        if self.state.last_stop_code != S.FAULT_OPERATOR_STOP:
            fail(f"5: last_stop_code {self.state.last_stop_code}, expected {S.FAULT_OPERATOR_STOP}")
        self.clear_log()
        self.spin_for(3.0)
        if not self.states or any(m.state != S.STATE_PASSIVE for m in self.states):
            fail(f"5: did not stay PASSIVE: states {sorted({STATE_NAMES.get(m.state) for m in self.states})}")
        print(f"5 OK: ERROR -> INIT -> PASSIVE ({sent} MODE_CLEAR sent), last_stop 12, held 3 s ({len(self.states)} "
              f"messages); during damping peak |dq| {peak:.2f} rad/s, max |dq| {still:.3f} rad/s at the clear", flush=True)

    def clear_to_passive(self, label, timeout=10.0):
        """From ERROR, send MODE_CLEAR every 0.25 s until the state leaves ERROR (the controller drops a clear during
        the first 0.2 s in ERROR and while the joints move), then check ERROR -> INIT -> PASSIVE. Returns how many
        MODE_CLEAR were sent."""
        self.clear_log()
        self.wait_for(lambda: self.states, 1.0)   # an ERROR message first in the log, so the sequence shows it
        start, sent = time.monotonic(), 0
        while self.in_state(S.STATE_ERROR) and time.monotonic() - start < timeout:
            self.request(M.MODE_CLEAR, f"{label} MODE_CLEAR")
            sent += 1
            self.wait_for(lambda: not self.in_state(S.STATE_ERROR), 0.25)
        if self.in_state(S.STATE_ERROR):
            fail(f"{label}: still ERROR {timeout} s after the first MODE_CLEAR ({sent} sent)")
        seen = self.wait_passive(label, 30.0)
        if seen != [S.STATE_ERROR, S.STATE_INIT, S.STATE_PASSIVE]:
            fail(f"{label}: states {[STATE_NAMES.get(s) for s in seen]} after MODE_CLEAR, expected ERROR -> INIT -> "
                 "PASSIVE")
        return sent

    def step6(self):
        self.step2("6a")
        seconds = self.go(M.MODE_PASSIVE, "6b MODE_PASSIVE", S.STATE_SIT_DOWN, S.STATE_PASSIVE, 20.0)
        print(f"6b OK: SIT_DOWN -> PASSIVE in {seconds:.2f} s (sim), loop_overrun_count "
              f"{self.state.loop_overrun_count}", flush=True)


def main():
    rclpy.init()
    check = Check()
    check.step1()
    check.step2("2")
    check.step3()
    check.step4()
    check.step5()
    check.step6()
    print("OK", flush=True)


if __name__ == "__main__":
    main()
