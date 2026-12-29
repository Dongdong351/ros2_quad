#!/usr/bin/env python3
"""Summarise a navigation run recorded by ros2 bag: goals, warnings by kind, safety gate, localization quality.

Usage: nav_report.py <bag_dir>
Needs: source scripts/env.sh. Run this first: it writes <bag_dir>/summary.pkl, which the other bag tools read.
Baked in: Nav2 commands at 10 Hz (used to turn counts into seconds).
"""
import sys, re, time, collections, pickle, numpy as np
sys.path.insert(0, __import__("os").path.dirname(__file__)); import rawbag as rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
d = sys.argv[1]
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=d, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
skip = {"/tf", "/tf_static", "/nav/depth_obstacle_points", "/nav/obstacle_points", "/plan", "/odom", "/nav/depth/image_raw", "/nav/depth/camera_info", "/battery_state"}
log, allowed, st, pose, cmd, raw, state, cnt = [], [], [], [], [], [], [], collections.Counter()
while r.has_next():
    name, data, t = r.read_next(); t *= 1e-9; cnt[name] += 1
    if name in skip: continue
    m = deserialize_message(data, types[name])
    if name == "/rosout": log.append((t, m.level, m.name, m.msg))
    elif name == "/localization_safety_gate/allowed": allowed.append((t, bool(m.data)))
    elif name == "/alignment_status":
        s = m.status[0]; kv = {k.key: k.value for k in s.values}
        st.append((t, s.message, float(kv.get("inlier_ratio", "nan")), float(kv.get("alignment_time_sec", "nan"))))
    elif name == "/localization/pose_with_covariance":
        p, q = m.pose.pose.position, m.pose.pose.orientation
        pose.append((t, p.x, p.y, np.arctan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))))
    elif name == "/cmd_vel_nav": cmd.append((t, m.linear.x, m.linear.y, m.angular.z))
    elif name == "/quad_cmd_vel_nav_raw": raw.append((t, m.linear.x, m.linear.y, m.angular.z))
    elif name == "/quad_state": state.append((t, getattr(m, "state", -1)))
pose, cmd, raw = np.array(pose), np.array(cmd), np.array(raw)
pickle.dump(dict(log=log, allowed=allowed, st=st, pose=pose, cmd=cmd, raw=raw), open(d + "/summary.pkl", "wb"))
hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t))
at = lambda t: pose[min(np.searchsorted(pose[:,0], t), len(pose)-1), 1:3]
print("recorded", hm(pose[0,0]), "->", hm(pose[-1,0]), {k: v for k, v in sorted(cnt.items())})
# One pose a second: summing every pose (29 Hz) also sums the pose jitter and gave about 1.5 times the real distance
sec = pose[np.searchsorted(pose[:,0], np.arange(pose[0,0], pose[-1,0], 1.0)).clip(0, len(pose)-1), 1:3]
print("distance travelled %.0f m" % np.linalg.norm(np.diff(sec, axis=0), axis=1).sum())
print("--- navigator / controller / gate events")
key = re.compile(r"Begin navigating|Goal succeeded|Goal canceled|Goal failed|Aborting|Unable to transform|safety gate (stopped|running)|point cloud stopped|mean scan processing|window_guard|tilt_guard|state transition|Reached|No valid|out of bounds|spin|backup|missed its desired", re.I)
last = None
for t, lvl, n, msg in log:
    if key.search(msg):
        k = (n, re.sub(r"[-+]?\d+\.?\d*", "N", msg)[:50])
        if k == last: continue
        last = k
        print("  %s %-24s (%.1f, %.1f) %s" % (hm(t), n[:24], *at(t), msg[:110]))
c = collections.Counter((n, re.sub(r"[-+]?\d+\.?\d*", "N", msg)[:80]) for t, lvl, n, msg in log if lvl >= 30)
print("--- warnings and errors by kind")
for (n, k), v in c.most_common(14): print("  x%-4d %-22s %s" % (v, n[:22], k))
print("--- safety gate: allowed changes", [(hm(t), a) for t, a in allowed if True][:1], "... false count", sum(1 for i in range(1, len(allowed)) if allowed[i-1][1] and not allowed[i][1]))
T = np.array([s[0] for s in st]); g = np.diff(T); inl = np.array([s[2] for s in st]); al = np.array([s[3] for s in st])
msgs = collections.Counter(s[1] for s in st)
print("--- localizer: %d scans, %.1f Hz, messages %s" % (len(st), len(st)/(T[-1]-T[0]), dict(msgs)))
print("   gaps between processed scans: 99%% %.2f s, max %.2f s; over 0.5 s: %d, over 1.0 s: %d; largest: %s" % (np.percentile(g,99), g.max(), (g>0.5).sum(), (g>1.0).sum(), ", ".join("%.2f s at %s (%.0f, %.0f)" % (g[i], hm(T[i]), *at(T[i])) for i in np.argsort(g)[-6:][::-1])))
print("   inlier ratio: median %.3f, 5%% %.3f, min %.3f at %s; alignment time median %.0f ms, 95%% %.0f ms, max %.0f ms" % (np.nanmedian(inl), np.nanpercentile(inl,5), np.nanmin(inl), hm(T[np.nanargmin(inl)]), 1e3*np.nanmedian(al), 1e3*np.nanpercentile(al,95), 1e3*np.nanmax(al)))
if len(cmd) and len(raw):
    mv = np.abs(raw[:,1:]).sum(axis=1) > 0.01
    print("--- Nav2 command: %d msgs, moving %.0f s; gate output zero while Nav2 asked to move: %.1f s" % (len(raw), mv.sum()/10, ((np.abs(cmd[:,1:]).sum(axis=1) < 1e-3)[np.searchsorted(cmd[:,0], raw[mv,0]).clip(0, len(cmd)-1)]).sum()/10))
col = [t for t, lvl, n, msg in log if "collision ahead" in msg]
print("--- collision-ahead warnings: %d" % len(col))
if col:
    b = collections.Counter(int(t)//5*5 for t in col)
    for k, v in sorted(b.items()): print("   %s x%-3d at (%.1f, %.1f) heading %.0f deg" % (hm(k), v, *at(k), np.degrees(pose[min(np.searchsorted(pose[:,0], k), len(pose)-1), 3])))
