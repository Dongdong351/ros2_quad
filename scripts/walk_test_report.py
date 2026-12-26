#!/usr/bin/env python3
"""Markdown table of real walking runs, one row per bag of record_walk_test.sh.

Usage (after `source scripts/env.sh`): walk_test_report.py [bag dir ...]   default: every folder in bags/walk_test/
       walk_test_report.py --self-test   no bag, no ROS

These are this script's own definitions. They compare real runs with each other, NOT with the simulation tables in the
model READMEs (we do not have their exact definitions).
- Only samples in STATE_WALK count. Segments come from /quad_state.velocity_command (what the policy saw):
  straight = only vx is not 0, turn = only wz is not 0. The first 1.0 s after each command change is dropped, so
  "straight s" and "turn s" are the time that is really used, and a command that keeps changing gives none.
- yaw wobble: std of the IMU yaw rate, straight. roll, pitch: std of the IMU angles, straight.
- vx actual/cmd: mean /odom vx / mean command, straight. wz actual/cmd: the same with the IMU yaw rate, turn.
  Backward and right-turn samples are sign-flipped first, so opposite directions in one bag do not cancel out.
- knee max: the motor's velocity feedback clips at 15 rad/s, so 15 means "15 or more".
- knee, torque and temperature maxima: largest of the 4 legs (absolute value for knee and torque) over all of WALK.
- stops: last_stop_detail values that first appear during the bag, and the increase of the two counters.
"-" means no data.
"""
import pathlib
import re
import sys

import numpy as np

STATE_WALK = 4   # quad_msgs/QuadState
SETTLE_S = 1.0
KINDS = ("hip_roll", "hip_pitch", "knee_pitch")
COLUMNS = ("policy", "run", "walk s", "straight s", "turn s", "yaw wobble °/s", "roll °", "pitch °", "vx actual/cmd",
           "wz actual/cmd", "knee max rad/s", "torque max N·m hip_roll", "torque max N·m hip_pitch",
           "torque max N·m knee", "temp max °C", "stops")


def max_abs(names, values, kind):
    """Largest |value| of the joints of this kind; NaN if there is none."""
    return max((abs(v) for n, v in zip(names, values) if n.endswith("_" + kind) and v == v), default=np.nan)


def roll_pitch_deg(q):
    roll = np.arctan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x ** 2 + q.y ** 2))
    pitch = np.arcsin(np.clip(2 * (q.w * q.y - q.z * q.x), -1, 1))
    return np.degrees(roll), np.degrees(pitch)


def read_bag(path):
    """Rows per topic, each row starting with its time in s. Absent topics give an empty list."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    def temperature(m):
        return max((v for joint in m.interface_values for n, v in zip(joint.interface_names, joint.values)
                    if n == "temperature" and v == v), default=np.nan)

    extract = {
        "/quad_state": lambda m: (m.state, *m.velocity_command, m.loop_overrun_count, m.policy_deadline_miss_count,
                                  m.last_stop_detail),
        "/imu/data": lambda m: (m.angular_velocity.z, *roll_pitch_deg(m.orientation)),
        "/odom": lambda m: (m.twist.twist.linear.x,),
        "/joint_states": lambda m: (max_abs(m.name, m.velocity, "knee_pitch"),
                                    *(max_abs(m.name, m.effort, kind) for kind in KINDS)),
        "/dynamic_joint_states": lambda m: (temperature(m),),
    }
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(extract)))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types() if t.name in extract}
    rows = {topic: [] for topic in extract}
    while reader.has_next():
        topic, data, _ = reader.read_next()
        msg = deserialize_message(data, types[topic])   # all five have a header
        rows[topic].append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, *extract[topic](msg)))
    return rows


def compute(rows):
    """The table cells after policy and run: numbers (NaN: no data) and the stops text."""
    if not rows["/quad_state"]:
        return [np.nan] * (len(COLUMNS) - 3) + ["-"]
    t = np.array([r[0] for r in rows["/quad_state"]])
    walk = np.array([r[1] for r in rows["/quad_state"]]) == STATE_WALK
    cmd = np.array([r[2:5] for r in rows["/quad_state"]], dtype=float)
    vx, vy, wz = cmd.T
    straight = walk & (vx != 0) & (vy == 0) & (wz == 0)
    turn = walk & (vx == 0) & (vy == 0) & (wz != 0)
    changed = np.r_[False, (cmd[1:] != cmd[:-1]).any(axis=1)]
    last_change = np.maximum.accumulate(np.where(changed, t, -np.inf))

    def samples(topic, width):
        """Values of a topic, the /quad_state row held at each sample, and whether the command has settled."""
        data = np.array(rows[topic], dtype=float).reshape(-1, width + 1)
        held = np.searchsorted(t, data[:, 0], side="right") - 1
        data, held = data[held >= 0], held[held >= 0]
        return data[:, 1:], held, data[:, 0] - last_change[held] >= SETTLE_S

    def ratio(actual, command):
        sign = np.sign(command)
        return np.mean(actual * sign) / np.mean(command * sign) if len(actual) else np.nan

    def std(values):
        return np.std(values) if len(values) else np.nan

    def largest(values):
        return np.fmax.reduce(values, initial=np.nan)   # ignores NaN

    dt = np.diff(t, append=t[-1])
    settled = t - last_change >= SETTLE_S
    imu, held, ok = samples("/imu/data", 3)
    on_straight, on_turn = ok & straight[held], ok & turn[held]
    odom, odom_held, odom_ok = samples("/odom", 1)
    odom_straight = odom_ok & straight[odom_held]
    joints, joints_held, _ = samples("/joint_states", 4)
    temperature, temperature_held, _ = samples("/dynamic_joint_states", 1)

    details = [r[7] for r in rows["/quad_state"]]
    stops = [d for d in dict.fromkeys(details) if d and d != details[0]]
    for label, column in (("overrun", 5), ("late", 6)):
        # Only rises: a restarted controller counts from 0 again.
        rise = sum(max(b[column] - a[column], 0) for a, b in zip(rows["/quad_state"], rows["/quad_state"][1:]))
        if rise:
            stops.append(f"{label} +{rise}")
    return [dt[walk].sum(), dt[straight & settled].sum(), dt[turn & settled].sum(),
            np.degrees(std(imu[on_straight, 0])), std(imu[on_straight, 1]), std(imu[on_straight, 2]),
            ratio(odom[odom_straight, 0], vx[odom_held[odom_straight]]),
            ratio(imu[on_turn, 0], wz[held[on_turn]]),
            *(largest(joints[walk[joints_held], i]) for i in range(4)),
            largest(temperature[walk[temperature_held], 0]), ", ".join(stops) or "none"]


def line(cells):
    cells = [c if isinstance(c, str) else "-" if np.isnan(c) else f"{c:.2f}" for c in cells]
    return "| " + " | ".join(cells) + " |"


def self_test():
    # 100 Hz, 20 s: stand 1 s, straight 0.4 m/s to 11 s, left turn to 15 s, right turn to 19 s, then an error.
    t = np.arange(0, 20, 0.01)
    state = np.where((t >= 1) & (t < 19), STATE_WALK, 2)
    vx = np.where((t >= 1) & (t < 11), 0.4, 0.0)
    wz = np.select([(t >= 11) & (t < 15), (t >= 15) & (t < 19)], [0.5, -0.5], 0.0)
    rate = np.where(t < 11, 0.1 * np.sin(2 * np.pi * t), 0.8 * wz)
    rate[(t >= 1) & (t < 1.99)] = 50.0   # transient: must be dropped
    knee = np.where(state == STATE_WALK, 7.0, 99.0)   # 99 outside WALK: must be dropped
    rows = {
        "/quad_state": [(a, s, x, 0.0, z, 3 + (a > 5), 0, "TILT" if a > 19 else "OLD")
                        for a, s, x, z in zip(t, state, vx, wz)],
        "/imu/data": [(a, r, 2.0, 0.0) for a, r in zip(t, rate)],
        "/odom": [],
        "/joint_states": [(a, k, 1.0, 2.0, np.nan) for a, k in zip(t, knee)],
        "/dynamic_joint_states": [],
    }
    row = dict(zip(COLUMNS[2:], compute(rows)))
    assert abs(row["walk s"] - 18) < 0.05 and abs(row["straight s"] - 9) < 0.05 and abs(row["turn s"] - 6) < 0.05, row
    assert abs(row["yaw wobble °/s"] - np.degrees(0.1 / np.sqrt(2))) < 0.05, row
    assert row["roll °"] == 0 and abs(row["wz actual/cmd"] - 0.8) < 1e-9, row
    assert row["knee max rad/s"] == 7 and row["torque max N·m hip_pitch"] == 2, row
    assert np.isnan([row["vx actual/cmd"], row["torque max N·m knee"], row["temp max °C"]]).all(), row
    assert row["stops"] == "TILT, overrun +1", row
    assert line([np.nan, 1.0, "x"]) == "| - | 1.00 | x |"
    rows["/odom"] = [(a, 0.3) for a in t]
    assert abs(compute(rows)[6] - 0.75) < 1e-9
    assert len(compute(dict.fromkeys(rows, []))) == len(COLUMNS) - 2
    assert max_abs(["FL_hip_pitch", "FL_knee_pitch", "RR_knee_pitch"], [9.0, -3.0, np.nan], "knee_pitch") == 3
    print("self-test OK")


def main():
    if sys.argv[1:] == ["--self-test"]:
        return self_test()
    root = pathlib.Path(__file__).resolve().parent.parent / "bags" / "walk_test"
    bags = [pathlib.Path(a).resolve() for a in sys.argv[1:]] or [p for p in root.glob("*") if p.is_dir()]
    if not bags:
        sys.exit(f"No bags in {root}")
    print(line(COLUMNS))
    print("|" + "---|" * len(COLUMNS))
    failed = False
    for bag in sorted(bags, key=lambda p: p.name):
        name = re.fullmatch(r"(.+?)_(\d{8}_\d{6}.*)", bag.name)
        try:
            print(line([*(name.groups() if name else (bag.name, "-")), *compute(read_bag(bag))]), flush=True)
        except RuntimeError as e:   # rosbag2: e.g. no metadata.yaml after the E-stop cut the Jetson's power
            failed = True
            print(f"{bag}: {e}\n  Recording cut off? Try: ros2 bag reindex -s mcap {bag}", file=sys.stderr)
    sys.exit(failed)


if __name__ == "__main__":
    main()
