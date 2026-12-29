#!/usr/bin/env python3
"""Browser 3D viewer: saved maps (maps/3d/<map>/map.ply + glim_dump/traj_lidar.txt) and the running GLIM map.

Usage: map_viewer.py [--bind IP] [--port 8768] [--maps DIR] [--goals] [--set-pose [--base-height M]]
  --goals  a click on the live map, then "보내기", sends a Nav2 goal. The robot walks when Nav2 runs,
           quad_bringup tp_bridge.launch.py (twist_mux) runs and the controller is in WALK.
           The TP app or dashboard joystick always overrides Nav2.
           Anyone who can open this page can then move the robot, so it is off unless asked for.
           "왕복 시작" drives between the robot's position and the click for a set number of laps. It goes on when
           the page is closed, and ends for good on any cancel, joystick input, failure or when the robot leaves WALK.
  --set-pose  "내 위치 지정" on the live page: press and drag on the map, then "이 위치로 지정", publishes /initialpose
           for the saved-map localizer (like RViz "2D Pose Estimate"). Shown only while the localizer runs.
           There is no login: anyone on the network can then change where the robot thinks it is, and Nav2
           drives by that. Off unless asked for; use a dedicated Wi-Fi at a demo.
  "지나간 경로 지우기" on the live page (POST /api/clear_path) clears the drawn trail and distance; works without --goals.
       map_viewer.py --self-test
Start it with scripts/map_viewer.sh: it sources the ROS environment (scripts/env.sh, domain 7) and runs on NAV_CPUS.
Saved maps work without ROS; the live view needs rclpy and is reported as unavailable otherwise.
"""
import argparse
from collections import deque
from functools import lru_cache, partial
from http.client import HTTPConnection
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import pathlib
import signal
import socket
import subprocess
import sys
import tempfile
from threading import Lock, Thread
import time
from types import SimpleNamespace
from urllib.parse import parse_qs, urlsplit

import numpy as np

WS = pathlib.Path(__file__).resolve().parent.parent
WEB = pathlib.Path(__file__).resolve().parent / "web"
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/viewer.js": ("viewer.js", "text/javascript; charset=utf-8"),
    "/style.css": ("style.css", "text/css; charset=utf-8"),
}
LIVE_TOPICS = {"map": "/map_3d", "scan": "/glim_ros/aligned_points_corrected", "pose": "/glim_ros/lidar_pose_corrected",
               # Differences from the saved map (map_change_node.py, only with map_changes:=true), map frame.
               "removed": "/quad_map_changes/removed", "added": "/quad_map_changes/added"}
# Localizing on a saved map (scripts/run_localization.sh): the localizer publishes the map it loaded and
# where GLIM's own frame sits in it, so GLIM's pose and scan are moved into the map frame before drawing.
LOCALIZATION_MAP_TOPIC, LOCAL_FRAME = "/initial_map", "glim_map"
# Shown when present: the localizer's own status line and the path Nav2 is following (map frame).
STATUS_TOPIC, PLAN_TOPIC = "/localization_status/status", "/plan"
NAV_CMD_TOPIC = "/cmd_vel_nav"  # what goes on from Nav2 (zeros while the safety gate stops it), before twist_mux
GATE_TOPIC = "/localization_safety_gate/allowed"  # false: the gate stops Nav2 (nav2.launch.py safety_gate:=true)
MAX_GOAL_M = 50.0  # a click farther than this from the robot is a mistake, not a goal
MIN_SHUTTLE_M = 1.0  # B closer than this could count as reached at once: 0.30 m goal tolerance + 0.5 m LiDAR offset
MAX_LAPS = 20  # a shuttle goes on without the page open, so this bounds an unattended run
DWELL_S = 2.0  # shuttle: pause before each leg. Before the first one it lets the cancelled old goal finish
# base_link above the floor while standing. shortcut: from logs, not a ruler: base_link z was -0.058 (2026-12-26) and
# -0.032 (2026-12-23) in two localized standing runs, floor z -0.41 (2026-12-23). Measure it, then change it here.
BASE_HEIGHT_M = 0.36
MAP_MARGIN_M = 1.0  # a hand-set pose may be this far outside the map points
# The floor the robot started on (same values as in grid_map_node.py). The map origin is the LiDAR at the start: 0.41 and
# 0.45 m above the floor standing (two real maps), 0.13-0.17 m lying. Found within START_RADIUS, then refined +-START_TOL on the whole map.
START_FLOOR, START_RADIUS, START_TOL, MIN_FLOOR_POINTS = (-0.60, -0.03), 3.0, 0.06, 100  # m, m, m, points
XYZ_HEADER = ["property float x", "property float y", "property float z", "end_header"]


def ply_layout(path):
    """(vertex count, data offset) of an xyz float32 PLY as written by export_map.py / map_preview.py."""
    with open(path, "rb") as f:
        head = f.read(4096)
    end = head.find(b"end_header\n")
    lines = head[:end + 10].decode("ascii", "replace").splitlines()
    vertex = [line for line in lines if line.startswith("element vertex ")]
    if end < 0 or "format binary_little_endian 1.0" not in lines or lines[-4:] != XYZ_HEADER or len(vertex) != 1:
        raise ValueError(f"{path}: not an xyz float32 PLY")
    count, offset = int(vertex[0].split()[2]), end + len(b"end_header\n")
    if path.stat().st_size != offset + count * 12:
        raise ValueError(f"{path}: truncated")
    return count, offset


def find_maps(root):
    return {p.parent.name: p.parent for p in sorted(pathlib.Path(root).glob("*/map.ply"))}


@lru_cache(maxsize=64)
def map_info(directory, _mtime):
    info = {"name": directory.name, "points": ply_layout(directory / "map.ply")[0], "created": None,
            "submaps": sum(p.is_dir() and p.name.isdigit() for p in (directory / "glim_dump").glob("*"))}
    if (directory / "metadata.json").exists():
        info["created"] = json.loads((directory / "metadata.json").read_text()).get("created")
    traj = load_trajectory(directory)
    if len(traj) > 1:
        info["duration_s"] = float(traj[-1, 0] - traj[0, 0])
        info["path_m"] = float(np.linalg.norm(np.diff(traj[:, 1:4], axis=0), axis=1).sum())
        info["end_offset_m"] = (traj[-1, 1:4] - traj[0, 1:4]).tolist()
    return info


def load_trajectory(directory):
    """Optimized per-scan LiDAR positions (TUM: stamp x y z qx qy qz qw)."""
    path = directory / "glim_dump" / "traj_lidar.txt"
    return np.loadtxt(path, ndmin=2)[:, :4] if path.exists() and path.stat().st_size else np.empty((0, 4))


def rotation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def parse_goal(body, robot):
    """(x, y, yaw) for a clicked goal: the robot arrives facing the way it travelled. ValueError if unusable."""
    data = json.loads(body)
    x, y = float(data["x"]), float(data["y"])
    if not (math.isfinite(x) and math.isfinite(y)) or math.dist((x, y), robot[:2]) > MAX_GOAL_M:
        raise ValueError(f"목표가 너무 멂 ({MAX_GOAL_M:.0f} m 이내)")
    return x, y, math.atan2(y - robot[1], x - robot[0])


def parse_shuttle(body, robot):
    """((x, y) of B, laps) for a shuttle from the robot's position. ValueError if unusable."""
    x, y, _ = parse_goal(body, robot)
    if math.dist((x, y), robot[:2]) < MIN_SHUTTLE_M:
        raise ValueError(f"B가 너무 가까움 ({MIN_SHUTTLE_M:.0f} m 이상)")
    laps = json.loads(body)["laps"]
    if type(laps) is not int or not 1 <= laps <= MAX_LAPS:
        raise ValueError(f"왕복 횟수는 1~{MAX_LAPS}")
    return (x, y), laps


class Shuttle:
    """Drive A -> B -> A, laps times: decides the next leg, sends nothing itself. Anything but a normal arrival ends
    it, and an ended one never sends again. Every start makes a new object and a leg's result goes to the object that
    sent it, so a late result of an old shuttle cannot touch the new one. Call with LiveMap.lock held."""

    def __init__(self, a, b, laps, now):
        self.ends, self.laps = {"A": tuple(a), "B": tuple(b)}, laps
        self.leg = 0  # legs done; even: the next one goes to B
        self.state, self.reason, self.due = "waiting", None, now + DWELL_S

    @property
    def active(self):
        return self.state in ("waiting", "driving")

    def end(self, reason):
        if self.active:
            self.state, self.reason = "ended", reason

    def next_leg(self, now, problem=None):
        """(x, y, yaw) when a leg must be sent now, else None. problem: why the robot must not drive; ends it."""
        if self.state != "waiting" or now < self.due:
            return None
        if problem:
            return self.end(problem)
        self.state = "driving"
        start, to = (self.ends[name] for name in ("BA" if self.leg % 2 else "AB"))
        return *to, math.atan2(to[1] - start[1], to[0] - start[0])

    def on_result(self, status, now):
        """status: action_msgs/GoalStatus of the leg. 4 SUCCEEDED, 5 CANCELED, 6 ABORTED (also when pre-empted)."""
        if self.state != "driving":
            return
        if status != 4:
            return self.end("정지 요청" if status == 5 else "Nav2가 목표를 포기했거나 다른 목표로 바뀜")
        self.leg += 1
        self.state, self.due = "finished" if self.leg == 2 * self.laps else "waiting", now + DWELL_S

    def report(self):
        return {"lap": min(self.leg // 2 + 1, self.laps), "laps": self.laps, "to": "A" if self.leg % 2 else "B",
                "state": self.state, "reason": self.reason, "a": self.ends["A"], "b": self.ends["B"]}


def base_floor(p):
    """(floor z, z of the densest layer of the whole map). Same rule as base_floor in grid_map_node.py."""
    edges = np.arange(-3, 1, 0.02)
    hist, z = np.histogram(p[:, 2], bins=edges)[0], edges[:-1] + 0.01
    near = np.histogram(p[np.hypot(p[:, 0], p[:, 1]) <= START_RADIUS, 2], bins=edges)[0]
    near[(edges[:-1] < START_FLOOR[0] - 0.001) | (edges[1:] > START_FLOOR[1])] = 0
    densest = best = hist.argmax()
    if near.max() >= MIN_FLOOR_POINTS:
        best = np.where(np.abs(z - z[near.argmax()]) < START_TOL + 0.001, hist, 0).argmax()
    return z[best], z[densest]


def map_extent(xyz):
    """(low xy, high xy, floor z) of a map cloud, or None when it has no floor. The floor is the one the
    robot started on, as in grid_map_node.py (/map itself exists only while Nav2 runs)."""
    if not ((xyz[:, 2] >= -3) & (xyz[:, 2] < 0.98)).any():  # the range base_floor looks at
        return None
    return xyz[:, :2].min(axis=0).tolist(), xyz[:, :2].max(axis=0).tolist(), float(base_floor(xyz)[0])


def parse_pose(body, extent):
    """(x, y, yaw) for a hand-set robot pose inside the map. ValueError if unusable. Unlike a goal it is not
    compared with the current robot position: that position is unknown or wrong when this is used."""
    data = json.loads(body)
    x, y, yaw = (float(data[key]) for key in ("x", "y", "yaw"))
    low, high, _ = extent
    if not math.isfinite(yaw) or not all(  # a NaN or infinite x, y fails the comparison
            a - MAP_MARGIN_M <= v <= b + MAP_MARGIN_M for v, a, b in zip((x, y), low, high)):
        raise ValueError("pose outside the map")
    return x, y, yaw


def yaw_to_zw(yaw):
    """Quaternion (z, w) of a turn about the vertical axis; x and y are 0."""
    return math.sin(yaw / 2), math.cos(yaw / 2)


def subsample(xyz, max_points):
    keep = np.linspace(0, len(xyz) - 1, max_points, dtype=int) if len(xyz) > max_points else slice(None)
    return np.ascontiguousarray(xyz[keep], "<f4").tobytes()


def cloud_bytes(directory, max_points):
    path = directory / "map.ply"
    count, offset = ply_layout(path)
    return subsample(np.memmap(path, "<f4", "r", offset, (count, 3)), max_points)


class LiveMap:
    """Latest GLIM output. Callbacks only keep the message; points are converted when a browser asks."""

    def __init__(self, read_points):
        self.read_points = read_points
        self.lock = Lock()
        self.clouds = {}  # name -> (received, version, PointCloud2, placement in the map frame)
        self.version = 0  # never reused, or a new map after a dropped one could be taken for the cached old one
        self.map_saved = False  # the map came from LOCALIZATION_MAP_TOPIC, which is published only once
        self.local = None  # (received, R, t): LOCAL_FRAME in the map frame, from the localizer
        self.status = None  # latest label; published only when it changes
        self.status_alive = lambda: True  # False once the localizer is gone, so its last label is not shown
        self.changes_alive = lambda: True  # False once map_change_node is gone, so its last result is not shown
        self.gate_allowed = None  # False while the safety gate stops Nav2; published only when it changes
        self.gate_alive = lambda: True  # False once the gate is gone, so its last answer is not shown
        self.plan = None  # (received, [[x, y], ...])
        self.nav_cmd = None  # (received, {"x", "y", "yaw"}): m/s, m/s, rad/s
        self.send_goal = None  # set only when started with --goals
        self.set_pose = None  # set only when started with --set-pose
        self.cancel_goal = None  # set with either of them
        self.shuttle = None  # the last Shuttle started, also after it ended
        self.shuttle_error = "Nav2 목표가 꺼져 있음"  # why no shuttle can run here; None once start_live has set it up
        self.nav_goal_active = False  # Nav2 has an unfinished goal, from anyone
        self.walking = None  # (received, the controller is in WALK)
        self.spinner = None  # the ROS thread, set by start_live
        self.extent = (None, None)  # (map xyz, its map_extent)
        self.converted = {}  # name -> (version, xyz)
        self.pose = None  # (received, [x, y, z])
        self.mount = None  # rotation base_link <- livox_frame, from /tf_static
        self.axes = None  # base_link x, y, z directions in the map frame
        self.pose_times = deque(maxlen=50)
        self.path = deque(maxlen=20000)
        self.path_m = 0.0

    def on_tf(self, msg):
        for tf in msg.transforms:
            if tf.header.frame_id == "map" and tf.child_frame_id == LOCAL_FRAME:
                t = tf.transform.translation
                with self.lock:
                    self.local = (time.monotonic(), rotation(tf.transform.rotation), np.array([t.x, t.y, t.z]))
            elif tf.header.frame_id == "base_link" and tf.child_frame_id == "livox_frame":
                with self.lock:
                    self.mount = rotation(tf.transform.rotation)

    def on_status(self, msg):
        try:
            label = str(json.loads(msg.data)["label"])
        except (ValueError, KeyError, TypeError):
            label = msg.data[:80]
        with self.lock:
            self.status = label

    def on_plan(self, msg):
        points = [[round(p.pose.position.x, 2), round(p.pose.position.y, 2)] for p in msg.poses]
        with self.lock:
            self.plan = (time.monotonic(), points)

    def on_nav_cmd(self, msg):
        cmd = {"x": round(msg.linear.x, 2), "y": round(msg.linear.y, 2), "yaw": round(msg.angular.z, 2)}
        with self.lock:
            self.nav_cmd = (time.monotonic(), cmd)

    def on_gate(self, msg):
        with self.lock:
            self.gate_allowed = msg.data

    def on_goal_status(self, msg):
        with self.lock:
            self.nav_goal_active = any(goal.status in (1, 2, 3) for goal in msg.status_list)  # accepted to canceling

    def on_quad_state(self, msg):
        walking = msg.state == msg.STATE_WALK
        with self.lock:
            self.walking = (time.monotonic(), walking)
        if not walking:
            # The dashboard STOP during the pause at an end has no goal to cancel: leaving WALK is all that shows it.
            self.stop_shuttle("로봇이 WALK가 아님 (STOP 등)")

    def start_shuttle(self, shuttle):
        with self.lock:
            if self.shuttle:
                self.shuttle.end("새 왕복으로 바뀜")
            self.shuttle, self.nav_goal_active = shuttle, False
        self.cancel_goal()  # the old goal; the first leg waits DWELL_S so that this cannot hit it

    def end_shuttle(self, reason):
        """True when one was running. Does not cancel its Nav2 goal."""
        with self.lock:
            running = self.shuttle is not None and self.shuttle.active
            if running:
                self.shuttle.end(reason)
        return running

    def stop_shuttle(self, reason):
        if self.end_shuttle(reason):
            self.cancel_goal()

    def shuttle_problem(self, now):
        """Why a shuttle must not send a leg now, or None. Call with the lock held."""
        if self.shuttle_error:
            return self.shuttle_error
        if self.pose is None or now - self.pose[0] > 2.0:
            return "로봇 위치를 모름"
        if not self.status_alive() or self.status != "Tracking":
            return "위치 추정이 추종 중이 아님"
        if self.gate_allowed is False and self.gate_alive():
            return "위치 추정 이상으로 Nav2 정지 중"
        if self.walking is None or now - self.walking[0] > 1.0 or not self.walking[1]:
            return "로봇이 WALK가 아님"
        return None

    def shuttle_step(self, now):
        """(shuttle, (x, y, yaw)) when a leg must be sent now, else None."""
        with self.lock:
            problem = self.shuttle_problem(now) or ("다른 목표가 실행 중" if self.nav_goal_active else None)
            leg = self.shuttle and self.shuttle.next_leg(now, problem)
            return (self.shuttle, leg) if leg else None

    def placement(self, msg, now):
        """(R, t) that moves a message into the map frame: (None, None) when it is already there, and None
        while the localizer has not found the robot (or has stopped), so nothing is drawn in the wrong place.
        Call with the lock held."""
        if msg.header.frame_id != LOCAL_FRAME:
            return None, None
        return self.local[1:] if self.local and now - self.local[0] < 2.0 else None

    def on_cloud(self, name, msg, saved=False):
        now = time.monotonic()
        with self.lock:
            placed = self.placement(msg, now)
            if placed is None:
                return
            self.version += 1
            self.clouds[name] = (now, self.version, msg, placed)
            if name == "map":
                self.map_saved = saved

    def on_pose(self, msg):
        now, p = time.monotonic(), msg.pose.position
        xyz = np.array([p.x, p.y, p.z])
        with self.lock:
            placed = self.placement(msg, now)
            if placed is None:
                return
            if placed[0] is not None:
                xyz = placed[0] @ xyz + placed[1]
            if self.mount is not None:  # the pose is the pitched LiDAR's: undo its mounting to get the body
                body = rotation(msg.pose.orientation) @ self.mount.T
                self.axes = (body if placed[0] is None else placed[0] @ body).T.round(3).tolist()
            xyz = [round(float(v), 3) for v in xyz]
            if self.pose and now - self.pose[0] > 5.0:
                # GLIM publishes a pose every scan, so a long gap means a new SLAM session, or that the localizer
                # lost the robot: then the pose jumps, so the path starts again, but the saved map stays.
                self.path.clear()
                self.path_m = 0.0
                if "map" in self.clouds and not self.map_saved and self.clouds["map"][0] <= self.pose[0]:
                    del self.clouds["map"]
            self.pose = (now, xyz)
            self.pose_times.append(now)
            step = math.dist(self.path[-1], xyz) if self.path else math.inf
            if step >= 0.05:
                self.path_m += 0 if step == math.inf else step
                self.path.append(xyz)

    def clear_path(self):
        with self.lock:
            self.path.clear()
            self.path_m = 0.0

    def points(self, name):
        with self.lock:
            if name not in self.clouds:
                return None
            _, version, msg, (turn, shift) = self.clouds[name]
            cached = self.converted.get(name)
        if cached and cached[0] == version:
            return cached[1]
        xyz = np.asarray(self.read_points(msg, field_names=("x", "y", "z"), skip_nans=True), "<f4").reshape(-1, 3)
        if turn is not None:
            xyz = (xyz @ turn.T + shift).astype("<f4")
        with self.lock:
            self.converted[name] = (version, xyz)
        return xyz

    def map_extent(self):
        """map_extent of the live map, computed once per map version. None while no map is known."""
        xyz = self.points("map")
        if xyz is None or not len(xyz):
            return None
        cached = self.extent
        if cached[0] is not xyz:
            cached = self.extent = (xyz, map_extent(xyz))
        return cached[1]

    def state(self):
        can_set_pose = self.set_pose is not None and self.status_alive()
        extent = self.map_extent() if can_set_pose else None
        changes_alive = self.changes_alive()
        now = time.monotonic()
        with self.lock:
            clouds = {
                name: {"version": version, "age": round(now - received, 1), "points": msg.width * msg.height}
                for name, (received, version, msg, _) in self.clouds.items()
            }
            recent = [t for t in self.pose_times if now - t < 2.0]
            path = list(self.path)
            pose = None if self.pose is None else {"xyz": self.pose[1], "axes": self.axes, "age": round(now - self.pose[0], 1)}
            path_m = self.path_m
            localizing = self.local is not None and now - self.local[0] < 2.0
            status = self.status if self.status_alive() else None
            # Nav2 replans about once a second while it drives; an older plan belongs to a finished goal.
            plan = self.plan[1] if self.plan and pose and now - self.plan[0] < 3.0 else []
            plan = [[x, y, pose["xyz"][2]] for x, y in plan]  # drawn at the robot's height, not at map z = 0
            # Nav2 publishes only while it drives, so an older command is no longer in force.
            nav_cmd = self.nav_cmd[1] if self.nav_cmd and now - self.nav_cmd[0] < 1.0 else None
            gate_allowed = self.gate_allowed if self.gate_alive() else None
            shuttle = self.shuttle and self.shuttle.report()
        sampled = path[:: max(1, len(path) // 2000)]
        if path and sampled[-1] is not path[-1]:
            sampled.append(path[-1])  # always end the drawn path at the robot
        return {
            "available": True, "goals": self.send_goal is not None, "set_pose": can_set_pose,
            "floor_z": extent and extent[2], "domain": os.environ.get("ROS_DOMAIN_ID", "0"),
            "topics": dict(LIVE_TOPICS, map=LOCALIZATION_MAP_TOPIC) if localizing else LIVE_TOPICS,
            "map": clouds.get("map"), "scan": clouds.get("scan"), "pose": pose, "path_m": round(path_m, 2),
            "removed": clouds.get("removed") if changes_alive else None,
            "added": clouds.get("added") if changes_alive else None,
            "rate_hz": round((len(recent) - 1) / (recent[-1] - recent[0]), 1) if len(recent) > 1 else 0.0,
            "path": sampled, "localization": status, "plan": plan[:: max(1, len(plan) // 500)],
            "plan_m": round(sum(math.dist(a, b) for a, b in zip(plan, plan[1:])), 2),
            "nav_cmd": nav_cmd, "gate_allowed": gate_allowed, "shuttle": shuttle,
        }


def start_live(goals, set_pose, base_height):
    """(LiveMap, None) when ROS 2 is available, else (None, reason). goals: also allow sending Nav2 goals.
    set_pose: also allow setting the robot pose by hand, base_height metres above the map's floor."""
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import Path
        from sensor_msgs.msg import PointCloud2
        from std_msgs.msg import Bool, String
        from sensor_msgs_py.point_cloud2 import read_points_numpy
        from tf2_msgs.msg import TFMessage
    except ImportError as error:
        return None, f"ROS 2 환경 없음 ({error}). scripts/map_viewer.sh로 실행하세요."
    # Signals stay with stop() in main; rclpy is shut down after the HTTP server loop.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("map_viewer")
    live = LiveMap(read_points_numpy)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(PointCloud2, LIVE_TOPICS["map"], partial(live.on_cloud, "map"), latched)
    node.create_subscription(PointCloud2, LOCALIZATION_MAP_TOPIC, partial(live.on_cloud, "map", saved=True), latched)
    for name in ("removed", "added"):
        node.create_subscription(PointCloud2, LIVE_TOPICS[name], partial(live.on_cloud, name), latched)
    live.changes_alive = lambda: node.count_publishers(LIVE_TOPICS["removed"]) > 0
    node.create_subscription(TFMessage, "/tf", live.on_tf, qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf_static", live.on_tf, QoSProfile(  # several publishers: keep more than 1
        depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    node.create_subscription(String, STATUS_TOPIC, live.on_status, latched)
    live.status_alive = lambda: node.count_publishers(STATUS_TOPIC) > 0
    node.create_subscription(Path, PLAN_TOPIC, live.on_plan, qos_profile_sensor_data)
    node.create_subscription(Twist, NAV_CMD_TOPIC, live.on_nav_cmd, qos_profile_sensor_data)
    node.create_subscription(Bool, GATE_TOPIC, live.on_gate, latched)
    live.gate_alive = lambda: node.count_publishers(GATE_TOPIC) > 0
    if goals or set_pose:
        from action_msgs.srv import CancelGoal
        cancel = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal")
        # An empty request cancels every goal. Never waits, so it is harmless while Nav2 is not running.
        live.cancel_goal = lambda: cancel.call_async(CancelGoal.Request())
    if goals:
        goal_pub = node.create_publisher(PoseStamped, "/goal_pose", 1)  # bt_navigator turns it into a goal

        def goal_pose(x, y, yaw):
            msg = PoseStamped()
            msg.header.frame_id, msg.header.stamp = "map", node.get_clock().now().to_msg()
            msg.pose.position.x, msg.pose.position.y = x, y
            msg.pose.orientation.z, msg.pose.orientation.w = yaw_to_zw(yaw)
            return msg

        live.send_goal = lambda *goal: goal_pub.publish(goal_pose(*goal))
        try:
            from action_msgs.msg import GoalStatusArray
            from nav2_msgs.action import NavigateToPose
            from quad_msgs.msg import QuadState
            from rclpy.action import ActionClient
        except ImportError as error:  # only the shuttle needs these
            live.shuttle_error = f"왕복에 필요한 패키지 없음 ({error})"
        else:
            live.shuttle_error = None
            legs = ActionClient(node, NavigateToPose, "/navigate_to_pose")

            # All of this runs in the ROS thread. The HTTP thread only changes live.shuttle.
            def on_result(shuttle, future):
                with live.lock:
                    shuttle.on_result(future.result().status, time.monotonic())

            def on_answer(shuttle, future):
                goal = future.result()
                with live.lock:
                    if not goal.accepted:
                        shuttle.end("Nav2가 목표를 거절")
                    running = shuttle.active
                if running:
                    goal.get_result_async().add_done_callback(partial(on_result, shuttle))
                elif goal.accepted:  # ended while the goal was on its way, so the cancel may have come before it
                    goal.cancel_goal_async()

            def shuttle_tick():
                if live.shuttle is None or not live.shuttle.active:
                    return
                if not legs.server_is_ready():
                    return live.stop_shuttle("Nav2가 꺼져 있음")
                step = live.shuttle_step(time.monotonic())
                if step:
                    shuttle, leg = step
                    legs.send_goal_async(NavigateToPose.Goal(pose=goal_pose(*leg))).add_done_callback(
                        partial(on_answer, shuttle))

            node.create_timer(0.2, shuttle_tick)
            node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", live.on_goal_status, latched)
            node.create_subscription(QuadState, "/quad_state", live.on_quad_state, qos_profile_sensor_data)
            # The joystick overrides Nav2. During the pause at an end there is no goal its cancel could end.
            node.create_subscription(Twist, "/cmd_vel_teleop", lambda _: live.stop_shuttle("조이스틱 조작"), 10)
    if set_pose:
        pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)

        def send_pose(x, y, floor_z, yaw):
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id, msg.header.stamp = "map", node.get_clock().now().to_msg()
            pose = msg.pose.pose
            pose.position.x, pose.position.y, pose.position.z = x, y, floor_z + base_height
            pose.orientation.z, pose.orientation.w = yaw_to_zw(yaw)
            # RViz's defaults for x, y (0.5 m std) and yaw (15 degrees std).
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
            msg.pose.covariance[35] = 0.0685
            pose_pub.publish(msg)

        live.set_pose = send_pose
    # Best effort matches either publisher reliability and never queues stale scans.
    node.create_subscription(PointCloud2, LIVE_TOPICS["scan"], partial(live.on_cloud, "scan"), qos_profile_sensor_data)
    node.create_subscription(PoseStamped, LIVE_TOPICS["pose"], live.on_pose, qos_profile_sensor_data)

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:  # rclpy.try_shutdown() in main
            pass

    live.spinner = Thread(target=spin, name="ros-spin", daemon=True)
    live.spinner.start()
    return live, None


class Handler(BaseHTTPRequestHandler):
    def __init__(self, *args, root, live, **kwargs):
        self.root = root
        self.live = live  # LiveMap, or the reason the live view is unavailable
        super().__init__(*args, **kwargs)

    def log_message(self, *_args):
        pass

    def send_content(self, status, kind, content):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json_response(self, data):
        self.send_content(200, "application/json", json.dumps(data, ensure_ascii=False).encode())

    def refuse(self, status, reason):
        self.send_content(status, "application/json", json.dumps({"error": reason}, ensure_ascii=False).encode())

    def do_GET(self):
        url = urlsplit(self.path)
        maps = find_maps(self.root)  # only names listed here are served, so no path from the URL reaches the disk
        kind, _, name = url.path[5:].partition("/")
        try:
            if url.path in ASSETS:
                filename, mime = ASSETS[url.path]
                self.send_content(200, mime, (WEB / filename).read_bytes())
            elif url.path == "/api/maps":
                listing = []
                for directory in maps.values():
                    try:
                        listing.append(map_info(directory, (directory / "map.ply").stat().st_mtime))
                    except (OSError, ValueError) as error:
                        listing.append({"name": directory.name, "error": str(error)})
                self.json_response(listing)
            elif kind == "cloud" and name in maps:
                max_points = int(parse_qs(url.query).get("max", ["1000000"])[0])
                self.send_content(200, "application/octet-stream",
                                  cloud_bytes(maps[name], min(5_000_000, max(1000, max_points))))
            elif url.path == "/api/live":
                live = self.live
                self.json_response(live.state() if isinstance(live, LiveMap) else {"available": False, "reason": live})
            elif kind == "live" and name in ("map", "scan", "removed", "added") and isinstance(self.live, LiveMap):
                xyz = self.live.points(name)
                if xyz is None:
                    self.send_error(404)
                else:
                    max_points = int(parse_qs(url.query).get("max", ["1000000"])[0])
                    self.send_content(200, "application/octet-stream", subsample(xyz, min(5_000_000, max(1000, max_points))))
            elif kind == "trajectory" and name in maps:
                traj = load_trajectory(maps[name])[:, 1:4]
                step = max(1, len(traj) // 5000)
                self.json_response(np.round(traj[::step], 3).tolist())
            else:
                self.send_error(404)
        except ValueError:
            self.send_error(400)

    def do_POST(self):
        live = self.live
        # The custom header makes a browser refuse this request from any other website (no CORS answer here).
        if not isinstance(live, LiveMap) or self.headers.get("X-Map-Viewer") != "1":
            return self.send_error(403)
        if self.path == "/api/clear_path":  # only the drawn trail: sends nothing to the robot, so no --goals needed
            live.clear_path()
            return self.json_response({})
        if self.path == "/api/initialpose":
            return self.post_initial_pose(live)
        if live.send_goal is None:
            return self.send_error(403)
        try:
            if self.path == "/api/cancel":
                live.end_shuttle("정지 요청")
                live.cancel_goal()
                return self.json_response({})
            length = int(self.headers.get("Content-Length", 0))
            shuttle = self.path == "/api/shuttle"
            if not (shuttle or self.path == "/api/goal") or not 0 < length <= 200:
                return self.send_error(404)
            with live.lock:
                pose = live.pose
            if pose is None or time.monotonic() - pose[0] > 2.0:
                return self.send_error(409)  # no current robot position: the goal's heading would be a guess
            body = self.rfile.read(length)
            if shuttle:
                b, laps = parse_shuttle(body, pose[1])
                with live.lock:
                    problem = live.shuttle_problem(time.monotonic())
                if problem:
                    return self.refuse(409, problem)
                live.start_shuttle(Shuttle(pose[1][:2], b, laps, time.monotonic()))
                return self.json_response({})
            x, y, yaw = parse_goal(body, pose[1])
            live.end_shuttle("새 목표를 보냄")
            live.send_goal(x, y, yaw)
            self.json_response({"x": x, "y": y})
        except (ValueError, KeyError, TypeError) as error:
            self.refuse(400, str(error))

    def post_initial_pose(self, live):
        """Hand-set robot pose. No login: anyone on the network can send it while --set-pose is on."""
        if live.set_pose is None:
            return self.send_error(403)
        try:
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 200:
                raise ValueError("body size")
            body = self.rfile.read(length)
            if not live.status_alive():
                return self.refuse(409, "저장 지도 위치 추정이 켜져 있지 않습니다")
            extent = live.map_extent()
            if extent is None:  # never guess z = 0
                return self.refuse(409, "지도와 바닥 높이를 아직 모릅니다")
            x, y, yaw = parse_pose(body, extent)
        except (ValueError, KeyError, TypeError):
            return self.refuse(400, "지도 범위 밖이거나 잘못된 값입니다")
        live.end_shuttle("로봇 위치를 다시 지정함")
        live.cancel_goal()  # a goal planned from the old position must not go on from the new one
        live.set_pose(x, y, extent[2], yaw)
        self.json_response({"x": x, "y": y, "yaw": yaw})


def self_test():
    with tempfile.TemporaryDirectory() as d:
        run = pathlib.Path(d, "run1")
        (run / "glim_dump" / "000000").mkdir(parents=True)
        xyz = np.arange(30, dtype="<f4").reshape(10, 3)
        # Same header as export_map.py, including its comment line.
        (run / "map.ply").write_bytes(
            b"ply\nformat binary_little_endian 1.0\ncomment GLIM map frame\nelement vertex 10\n"
            b"property float x\nproperty float y\nproperty float z\nend_header\n" + xyz.tobytes())
        (run / "glim_dump" / "traj_lidar.txt").write_text("0 0 0 0 0 0 0 1\n2 3 4 0 0 0 0 1\n")
        pathlib.Path(d, "no_ply").mkdir()
        maps = find_maps(d)
        assert list(maps) == ["run1"], maps
        info = map_info(maps["run1"], 0)
        assert info["points"] == 10 and info["submaps"] == 1 and info["path_m"] == 5 and info["duration_s"] == 2, info
        assert cloud_bytes(maps["run1"], 100) == xyz.tobytes()
        assert np.array_equal(np.frombuffer(cloud_bytes(maps["run1"], 2), "<f4"), np.r_[xyz[0], xyz[9]])
        (run / "map.ply").write_bytes((run / "map.ply").read_bytes()[:-4])
        try:
            ply_layout(run / "map.ply")
            raise AssertionError("truncated PLY accepted")
        except ValueError:
            pass

    live = LiveMap(lambda msg, **_: msg.xyz)
    header = lambda frame: SimpleNamespace(frame_id=frame)  # noqa: E731
    cloud = lambda xyz, frame="map": SimpleNamespace(  # noqa: E731
        xyz=np.array(xyz, float), width=len(xyz), height=1, header=header(frame))
    pose = lambda x, frame="map": SimpleNamespace(  # noqa: E731
        pose=SimpleNamespace(position=SimpleNamespace(x=x, y=0.0, z=0.0)), header=header(frame))
    assert live.points("map") is None and live.state()["map"] is None
    live.on_cloud("map", cloud([[1, 2, 3]]))
    first = live.points("map")
    assert first.dtype == np.dtype("<f4") and first.tolist() == [[1, 2, 3]] and live.points("map") is first
    live.on_cloud("map", cloud([[4, 5, 6], [7, 8, 9]]))
    assert live.points("map").shape == (2, 3) and live.state()["map"] == {"version": 2, "age": 0.0, "points": 2}
    for x in (0.0, 0.01, 1.0, 2.0):
        live.on_pose(pose(x))
    state = live.state()
    assert state["path"] == [[0, 0, 0], [1, 0, 0], [2, 0, 0]] and state["path_m"] == 2.0, state
    live.clear_path()
    assert live.state()["path"] == [] and live.state()["path_m"] == 0
    live.on_pose(pose(5.0))  # starts a new path: no jump from the old last point
    state = live.state()
    assert state["path"] == [[5, 0, 0]] and state["path_m"] == 0, state
    live.on_pose(pose(6.0))
    assert live.state()["path_m"] == 1.0
    # Differences from the saved map: in the map frame, so drawn although the localizer has not found the robot.
    assert state["removed"] is None and state["added"] is None and live.points("removed") is None, state
    live.on_cloud("removed", cloud([[1, 1, 6], [1, 2, 6]]))
    live.on_cloud("added", cloud([]))  # no changes: a normal message
    state = live.state()
    assert state["removed"]["points"] == 2 and state["added"]["points"] == 0, state
    assert live.points("removed").tolist() == [[1, 1, 6], [1, 2, 6]] and live.points("added").shape == (0, 3)
    old_version = state["removed"]["version"]
    live.on_cloud("removed", cloud([[3, 3, 6]]))
    changes = live.state()["removed"]
    assert changes["version"] > old_version and changes["points"] == 1 and live.points("removed").tolist() == [[3, 3, 6]]
    live.pose = (live.pose[0] - 6.0, live.pose[1])  # pretend GLIM restarted after a 6 s gap
    live.clouds["map"] = (live.pose[0] - 1.0, *live.clouds["map"][1:])
    live.on_pose(pose(9.0))
    state = live.state()
    assert state["path"] == [[9, 0, 0]] and state["path_m"] == 0 and state["map"] is None, state
    assert state["removed"]["version"] == changes["version"] and state["added"], state  # a gap does not drop these
    live.changes_alive = lambda: False  # map_change_node stopped
    assert live.state()["removed"] is None and live.state()["added"] is None

    # Localizing: GLIM's frame is turned 90 degrees left and shifted 1 m along x in the saved map.
    live.on_pose(pose(5.0, LOCAL_FRAME))
    live.on_cloud("scan", cloud([[1, 0, 0]], LOCAL_FRAME))
    assert live.state()["pose"]["xyz"] == [9, 0, 0] and live.points("scan") is None  # not found yet: not drawn
    half = math.sqrt(0.5)
    live.on_tf(SimpleNamespace(transforms=[SimpleNamespace(
        header=header("map"), child_frame_id=LOCAL_FRAME, transform=SimpleNamespace(
            translation=SimpleNamespace(x=1.0, y=0.0, z=0.0), rotation=SimpleNamespace(x=0.0, y=0.0, z=half, w=half)))]))
    live.on_pose(pose(5.0, LOCAL_FRAME))
    live.on_cloud("scan", cloud([[1, 0, 0]], LOCAL_FRAME))
    state = live.state()
    assert state["pose"]["xyz"] == [1, 5, 0] and state["topics"]["map"] == LOCALIZATION_MAP_TOPIC, state
    assert np.allclose(live.points("scan"), [[1, 1, 0]], atol=1e-6), live.points("scan")
    # Body axes: a LiDAR pitched 90 degrees on a level robot, in the frame that is turned 90 degrees left.
    assert state["pose"]["axes"] is None, state  # mounting not known yet
    pitched = SimpleNamespace(x=0.0, y=half, z=0.0, w=half)
    live.on_tf(SimpleNamespace(transforms=[SimpleNamespace(
        header=header("base_link"), child_frame_id="livox_frame", transform=SimpleNamespace(rotation=pitched))]))
    turned = pose(5.0, LOCAL_FRAME)
    turned.pose.orientation = pitched
    live.on_pose(turned)
    assert np.allclose(live.state()["pose"]["axes"], [[0, 1, 0], [-1, 0, 0], [0, 0, 1]]), live.state()["pose"]
    live.mount = None
    # The localizer loses the robot for 6 s: the path starts again, the saved map (published once) stays.
    live.set_pose = lambda *_: None
    live.on_cloud("map", cloud([[0, 0, -0.41], [2, 2, -0.41]]), saved=True)
    saved_version, floor_z = live.state()["map"]["version"], live.state()["floor_z"]
    assert live.points("map").shape == (2, 3) and abs(floor_z + 0.41) < 0.011, floor_z  # not the dropped map's points
    live.pose = (live.pose[0] - 6.0, live.pose[1])
    live.clouds["map"] = (live.pose[0] - 1.0, *live.clouds["map"][1:])
    live.on_pose(pose(5.0, LOCAL_FRAME))
    state = live.state()
    assert state["path"] == [[1, 5, 0]] and state["map"]["version"] == saved_version, state
    assert state["floor_z"] == floor_z and live.map_extent()[:2] == ([0, 0], [2, 2]), state
    live.on_cloud("map", cloud([[3, 3, 3]]), saved=True)  # localizer restarted on another map
    assert live.points("map").tolist() == [[3, 3, 3]]
    live.on_cloud("map", cloud([[4, 4, 4]]))  # mapping again: this map is dropped after a gap, as before
    live.pose = (live.pose[0] - 6.0, live.pose[1])
    live.clouds["map"] = (live.pose[0] - 1.0, *live.clouds["map"][1:])
    live.on_pose(pose(5.0, LOCAL_FRAME))
    assert live.state()["map"] is None and live.points("map") is None
    live.on_cloud("map", cloud([[5, 5, 5]]))
    assert live.points("map").tolist() == [[5, 5, 5]]  # a new session's first map, not a cached one
    live.local = (live.local[0] - 3.0, *live.local[1:])  # the localizer stopped
    live.on_pose(pose(6.0, LOCAL_FRAME))
    assert live.state()["pose"]["xyz"] == [1, 5, 0] and live.state()["topics"] is LIVE_TOPICS

    assert live.state()["plan"] == [] and live.state()["localization"] is None
    at = lambda x, y: SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x, y=y)))  # noqa: E731
    live.on_plan(SimpleNamespace(poses=[at(1.0, 5.0), at(4.0, 9.0)]))
    live.on_status(SimpleNamespace(data='{"label": "Tracking", "phase": "tracking"}'))
    state = live.state()
    assert state["plan"] == [[1, 5, 0], [4, 9, 0]] and state["plan_m"] == 5 and state["localization"] == "Tracking", state
    live.plan = (live.plan[0] - 4.0, live.plan[1])  # the goal finished: Nav2 stopped publishing plans
    assert live.state()["plan"] == [] and live.state()["plan_m"] == 0

    assert live.state()["nav_cmd"] is None
    live.on_nav_cmd(SimpleNamespace(linear=SimpleNamespace(x=0.4049, y=-0.126), angular=SimpleNamespace(z=0.3)))
    assert live.state()["nav_cmd"] == {"x": 0.4, "y": -0.13, "yaw": 0.3}, live.state()["nav_cmd"]
    live.nav_cmd = (live.nav_cmd[0] - 1.1, live.nav_cmd[1])  # Nav2 stopped driving
    assert live.state()["nav_cmd"] is None

    assert live.state()["gate_allowed"] is None
    for allowed in (True, False):
        live.on_gate(SimpleNamespace(data=allowed))
        assert live.state()["gate_allowed"] is allowed
    live.gate_alive = lambda: False  # the gate stopped
    assert live.state()["gate_allowed"] is None

    assert parse_goal(b'{"x": 1, "y": 7}', [1, 5, 0]) == (1.0, 7.0, math.pi / 2) and not live.state()["goals"]
    for bad in (b'{"x": 1}', b'{"x": "a", "y": 0}', b'{"x": 1e999, "y": 0}', b'{"x": 99, "y": 5}', b"[1, 2]", b"x"):
        try:
            parse_goal(bad, [1, 5, 0])
            raise AssertionError(f"goal accepted: {bad}")
        except (ValueError, KeyError, TypeError):
            pass

    # Shuttle from A (1, 5) to B (1, 7): the order of the legs, and everything that ends it.
    robot, a, b = [1, 5, 0], (1, 5), (1.0, 7.0)
    assert parse_shuttle(b'{"x": 1, "y": 7, "laps": 20}', robot) == (b, 20)
    for bad in ("0", "21", "2.5", '"3"', "true", "null", "NaN"):
        try:
            parse_shuttle(b'{"x": 1, "y": 7, "laps": %s}' % bad.encode(), robot)
            raise AssertionError(f"laps accepted: {bad}")
        except (ValueError, TypeError):
            pass
    assert parse_shuttle(b'{"x": 1, "y": 6, "laps": 1}', robot) == ((1.0, 6.0), 1)
    for bad in (b'{"x": 1, "y": 7}', b'{"x": 1, "y": 56, "laps": 3}',  # no laps; B farther than MAX_GOAL_M
                b'{"x": 1, "y": 5, "laps": 3}', b'{"x": 1, "y": 5.99, "laps": 3}'):  # B at the robot; too close
        try:
            parse_shuttle(bad, robot)
            raise AssertionError(f"shuttle accepted: {bad}")
        except (ValueError, KeyError):
            pass
    run, now, sent = Shuttle(a, b, 3, 0.0), 0.0, []
    assert run.next_leg(DWELL_S - 0.1) is None  # the old goal gets time to end
    while run.active:
        now += DWELL_S
        sent.append(run.next_leg(now))
        assert run.next_leg(now + 99) is None and run.report()["state"] == "driving"  # one goal per leg
        run.on_result(4, now)
        assert run.next_leg(now + DWELL_S - 0.1) is None  # the pause at each end
    assert sent == [(*b, math.pi / 2), (*a, -math.pi / 2)] * 3 and run.state == "finished", sent
    assert run.next_leg(now + 99) is None and run.report()["lap"] == 3 and run.reason is None
    for status, reason in ((5, "정지 요청"), (6, "Nav2가 목표를 포기했거나 다른 목표로 바뀜"), (0, "Nav2가 목표를 포기했거나 다른 목표로 바뀜")):
        run = Shuttle(a, b, 3, 0.0)
        assert run.next_leg(2) and run.on_result(4, 10) is None and run.report()["to"] == "A" and run.next_leg(12)
        run.on_result(status, 20)
        assert (run.state, run.reason) == ("ended", reason) and run.next_leg(99) is None, run.report()
        run.on_result(4, 21)  # nothing brings an ended one back
        assert run.state == "ended" and run.next_leg(99) is None

    # The same inside LiveMap: what the robot and the operator do to it.
    live, calls = LiveMap(None), []
    live.cancel_goal = lambda: calls.append("cancel")
    quad_state = lambda state: SimpleNamespace(state=state, STATE_WALK=4)  # noqa: E731

    def start():
        """A new shuttle whose first leg is due, with everything in order."""
        live.shuttle_error = None
        live.on_status(SimpleNamespace(data='{"label": "Tracking"}'))
        live.on_pose(pose(1.0))
        live.on_quad_state(quad_state(4))
        live.on_gate(SimpleNamespace(data=True))
        shuttle = Shuttle(a, b, 3, time.monotonic() - DWELL_S)
        live.start_shuttle(shuttle)
        return shuttle

    step = lambda: live.shuttle_step(time.monotonic())  # noqa: E731
    assert live.state()["shuttle"] is None and step() is None and not live.end_shuttle("x")
    old = start()
    assert step() == (old, (*b, math.pi / 2)) and step() is None and live.state()["shuttle"]["state"] == "driving"
    new = start()  # replaces the driving one: old goal cancelled, its late result changes nothing
    assert old.state == "ended" and calls == ["cancel"] * 2, calls
    old.on_result(5, 0.0)
    old.on_result(4, 0.0)
    assert old.leg == 0 and new.state == "waiting" and new.leg == 0 and step()[0] is new
    live.end_shuttle("Nav2가 목표를 거절")  # as on_answer does for a rejected goal
    assert live.state()["shuttle"]["reason"] == "Nav2가 목표를 거절" and step() is None
    calls.clear()
    live.on_quad_state(quad_state(2))
    assert not calls  # nothing is running: no cancel that would hit someone else's goal
    for spoil, reason in (
            (lambda: live.on_status(SimpleNamespace(data='{"label": "Weak: poor match"}')), "위치 추정이 추종 중이 아님"),
            (lambda: live.on_gate(SimpleNamespace(data=False)), "위치 추정 이상으로 Nav2 정지 중"),
            (lambda: setattr(live, "pose", None), "로봇 위치를 모름"),
            (lambda: setattr(live, "walking", None), "로봇이 WALK가 아님"),
            (lambda: live.on_goal_status(SimpleNamespace(status_list=[SimpleNamespace(status=2)])), "다른 목표가 실행 중"),
            (lambda: live.on_quad_state(quad_state(2)), "로봇이 WALK가 아님 (STOP 등)"),  # STOP during the pause
            (lambda: live.stop_shuttle("조이스틱 조작"), "조이스틱 조작")):
        start()
        spoil()
        assert step() is None and live.state()["shuttle"]["reason"] == reason, live.state()["shuttle"]
        live.nav_goal_active = False
        assert step() is None  # and it stays ended

    start()
    live.on_gate(SimpleNamespace(data=False))
    live.gate_alive = lambda: False  # Nav2 runs without the gate: its last answer does not block
    assert step() is not None

    floor = [[x, y, -0.41] for x in range(0, 101, 10) for y in range(0, 101, 10)]
    extent = map_extent(np.array(floor + [[0, 0, 2.0], [0, 0, -1.0]], "<f4"))
    assert extent[:2] == ([0, 0], [100, 100]) and abs(extent[2] + 0.41) < 0.011, extent
    assert map_extent(np.array([[0, 0, 5.0]])) is None
    for stage_points, expected in ((200, -0.41), (99, -1.01)):  # a stage above a larger hall floor; too few points for one
        layers = np.repeat([[0, 0, -0.41], [5, 0, -0.27], [5, 0, -1.01]], [stage_points, 1000, 2000], axis=0)  # table tops
        assert abs(map_extent(layers.astype("<f4"))[2] - expected) < 0.021, stage_points
    assert parse_pose(b'{"x": 100.5, "y": 0, "yaw": -3}', extent) == (100.5, 0.0, -3.0)
    for bad in (b'{"x": 1, "y": 1}', b'{"x": 1e999, "y": 0, "yaw": 0}', b'{"x": NaN, "y": 0, "yaw": 0}',
                b'{"x": 1, "y": 1, "yaw": NaN}', b'{"x": 102, "y": 0, "yaw": 0}', b'{"x": 0, "y": -2, "yaw": 0}',
                b'{"x": "a", "y": 0, "yaw": 0}', b"[1, 2, 3]", b"x"):
        try:
            parse_pose(bad, extent)
            raise AssertionError(f"pose accepted: {bad}")
        except (ValueError, KeyError, TypeError):
            pass
    for yaw, zw in ((0, (0, 1)), (math.pi / 2, (half, half)), (math.pi, (1, 0)), (-math.pi / 2, (-half, half))):
        assert np.allclose(yaw_to_zw(yaw), zw), yaw

    # The request itself, over HTTP: what is refused, and that the goal is cancelled before the pose is sent.
    live, calls = LiveMap(lambda msg, **_: msg.xyz), []
    with ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, root=".", live=live)) as server:
        Thread(target=server.serve_forever, daemon=True).start()

        def post(body, headers, path="/api/initialpose", reason=False):
            connection = HTTPConnection(*server.server_address, timeout=5)
            connection.request("POST", path, body, headers)
            reply = connection.getresponse()
            answer = json.loads(reply.read())["error"] if reason else reply.status
            connection.close()
            return answer

        def get(path):
            connection = HTTPConnection(*server.server_address, timeout=5)
            connection.request("GET", path)
            reply = connection.getresponse()
            answer = reply.status, reply.read()
            connection.close()
            return answer

        assert get("/api/live/removed")[0] == 404
        live.on_cloud("removed", cloud([]))
        live.on_cloud("added", cloud([[1, 2, 3]]))
        assert get("/api/live/removed") == (200, b"")
        assert get("/api/live/added") == (200, np.array([1, 2, 3], "<f4").tobytes())

        good, ours = b'{"x": 90, "y": 90, "yaw": 1}', {"X-Map-Viewer": "1"}
        assert post(good, ours) == 403 and not live.state()["set_pose"]  # started without --set-pose
        live.set_pose = lambda *pose: calls.append(pose)
        live.cancel_goal = lambda: calls.append("cancel")
        assert post(good, {}) == 403
        assert post(good, ours) == 409 and live.state()["floor_z"] is None  # no map yet
        live.on_cloud("map", cloud([[0, 0, 5.0]]))
        assert post(good, ours) == 409  # a map without a floor
        live.on_cloud("map", cloud(floor))
        assert post(b'{"x": 900, "y": 90, "yaw": 1}', ours) == 400 and post(b"", ours) == 400
        live.status_alive = lambda: False
        assert post(good, ours) == 409 and not live.state()["set_pose"] and not calls  # localizer not running
        live.status_alive = lambda: True
        assert live.pose is None and post(good, ours) == 200  # no robot position needed, 127 m from the origin
        assert calls == ["cancel", (90.0, 90.0, live.state()["floor_z"], 1.0)] and live.state()["set_pose"], calls

        # Shuttle and single goal over HTTP.
        shuttle = lambda body=b'{"x": 1, "y": 7, "laps": 2}', headers=ours: post(body, headers, "/api/shuttle")  # noqa: E731
        calls.clear()
        assert shuttle() == 403  # started without --goals
        live.send_goal = lambda *goal: calls.append(goal)
        assert shuttle(headers={}) == 403 and shuttle() == 409  # no robot position
        live.on_pose(pose(1.0))
        live.on_status(SimpleNamespace(data='{"label": "Tracking"}'))
        live.on_quad_state(quad_state(4))
        assert shuttle() == 409 and live.shuttle is None  # nav2_msgs is not installed
        live.shuttle_error = None
        assert shuttle(b'{"x": 1, "y": 7, "laps": 21}') == 400 and shuttle(b'{"x": 1, "y": 7}') == 400
        near = b'{"x": 1, "y": 0.5, "laps": 2}'
        assert shuttle(near) == 400 and post(near, ours, "/api/shuttle", reason=True) == "B가 너무 가까움 (1 m 이상)"
        assert shuttle(b"") == 404 and shuttle(b" " * 201) == 404 and not calls and live.shuttle is None
        assert shuttle() == 200 and calls == ["cancel"], calls
        assert json.loads(get("/api/live")[1])["shuttle"] == {
            "lap": 1, "laps": 2, "to": "B", "state": "waiting", "reason": None, "a": [1, 0], "b": [1, 7]}
        assert post(b"{}", ours, "/api/cancel") == 200 and calls == ["cancel"] * 2
        assert live.shuttle.reason == "정지 요청"
        assert shuttle() == 200 and post(b'{"x": 1, "y": 7}', ours, "/api/goal") == 200
        assert calls[3:] == [(1.0, 7.0, math.pi / 2)] and live.shuttle.reason == "새 목표를 보냄", calls
        assert shuttle() == 200 and post(good, ours) == 200 and live.shuttle.reason == "로봇 위치를 다시 지정함"
        server.shutdown()
    print("self-test ok")


def stop(*_args):
    """End quietly on the first SIGINT or SIGTERM. Ctrl+C under ros2 launch arrives twice (from the terminal and from
    launch), and the second one must not interrupt the cleanup."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    sys.exit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument("--maps", type=pathlib.Path, default=WS / "maps" / "3d")
    parser.add_argument("--goals", action="store_true", help="a click on the live map sends a Nav2 goal")
    parser.add_argument("--set-pose", action="store_true",
                        help="a drag on the live map sets the robot pose for saved-map localization")
    parser.add_argument("--base-height", type=float, default=BASE_HEIGHT_M, metavar="M",
                        help="--set-pose: base_link above the floor while standing (default %(default)s)")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        return
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    live, reason = start_live(args.goals, args.set_pose, args.base_height)
    with ThreadingHTTPServer((args.bind, args.port), partial(Handler, root=args.maps, live=live or reason)) as server:
        port = server.server_address[1]
        # With 0.0.0.0 the address changes with the Wi-Fi network, so list every current one plus the mDNS name.
        hosts = [args.bind]
        if args.bind == "0.0.0.0":
            hosts = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
            hosts.append(f"{socket.gethostname()}.local")
        print(f"3D map viewer ({args.maps})")
        print(f"  live: ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')} {LIVE_TOPICS['map']}" if live else f"  live: {reason}")
        if live and args.goals:
            print("  goals: ON - a click on the live map makes the robot walk there (Nav2 + tp_bridge, WALK)")
        if live and args.set_pose:
            print("  set pose: ON - anyone who opens this page can change the robot's position on the saved map")
        for host in hosts:
            print(f"  http://{host}:{port}/", flush=True)
        try:
            server.serve_forever()
        finally:
            if live:
                import rclpy
                rclpy.try_shutdown()
                live.spinner.join(timeout=5)  # Python exiting under a running spin aborts with a core dump


if __name__ == "__main__":
    main()
