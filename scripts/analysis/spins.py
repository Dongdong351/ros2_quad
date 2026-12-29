#!/usr/bin/env python3
"""Why did Nav2 turn in place: one line per episode.

Usage: spins.py <bag_dir>
Needs: source scripts/env.sh, and <bag_dir>/summary.pkl: run nav_report.py on the same bag first.
Baked in: lookahead 1.2 m and turn-in-place angle 34 deg (Nav2 settings of the 0.40 m/s runs; compare with nav2.yaml), commands at 10 Hz.
"""
import sys, os, re, time, pickle, numpy as np
sys.path.insert(0, os.path.dirname(__file__)); import rawbag
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
d = sys.argv[1]; S = pickle.load(open(d + "/summary.pkl", "rb")); pose, raw, log = S["pose"], S["raw"], S["log"]
hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t))
r = rawbag.SequentialReader(); r.open(d); types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(["/plan"]); plans = []
while r.has_next():
    n, data, t = r.read_next(); m = deserialize_message(data, types[n]); plans.append((t*1e-9, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])))
PT = np.array([p[0] for p in plans])
begin = [(t, [float(x) for x in re.findall(r"\(([-\d.]+), ([-\d.]+)\)", m)[-1]]) for t, l, n, m in log if "Begin navigating" in m]
done = [t for t, l, n, m in log if "Goal succeeded" in m or "Goal canceled" in m or "Goal failed" in m]
col = np.array([t for t, l, n, m in log if "collision ahead" in m])
v, w = raw[:,1], raw[:,3]; spin = (np.abs(v) < 0.05) & (np.abs(w) > 0.1)
ep, cur = [], None
for i in range(len(raw)):
    if spin[i]:
        if cur is None: cur = [raw[i,0], raw[i,0], 0.0]
        cur[1] = raw[i,0]; cur[2] += w[i] * 0.1
    elif cur is not None and raw[i,0] - cur[1] > 0.5: ep.append(cur); cur = None
if cur: ep.append(cur)
def carrot_angle(t, L=1.2):
    j = np.searchsorted(PT, t) - 1
    if j < 0 or len(plans[j][1]) < 3: return np.nan
    a = plans[j][1]; i = min(np.searchsorted(pose[:,0], t), len(pose)-1); x, y, yaw = pose[i,1:]
    dist = np.hypot(a[:,0]-x, a[:,1]-y); c = dist.argmin(); far = np.where(dist[c:] >= L)[0]
    q = a[c + far[0]] if len(far) else a[-1]
    return np.degrees((np.arctan2(q[1]-y, q[0]-x) - yaw + np.pi) % (2*np.pi) - np.pi)
kinds = {}
print("start     dur   turned  place          what")
for t0, t1, ang in ep:
    i = min(np.searchsorted(pose[:,0], t0), len(pose)-1); x, y = pose[i,1:3]
    b = [b for b in begin if b[0] <= t0 + 0.5]; g = b[-1] if b else None
    since = t0 - g[0] if g else np.nan; togoal = np.hypot(g[1][0]-x, g[1][1]-y) if g else np.nan
    ncol = int(((col > t0 - 3) & (col < t0 + 0.3)).sum())
    ca = carrot_angle(t0 - 0.3)
    j = np.searchsorted(PT, t0) - 1
    # did the plan just change near the robot?
    jump = np.nan
    if j >= 1 and len(plans[j][1]) > 5 and len(plans[j-1][1]) > 5:
        a, bb = plans[j-1][1], plans[j][1]; nn = min(len(bb), 40); jump = np.min(np.linalg.norm(bb[:nn, None, :] - a[None, :, :], axis=2), axis=1).max()
    if since < 4: kind = "start of a goal: turn to the path"
    elif togoal < 0.5: kind = "at the goal: turn to the goal heading"
    elif ncol >= 3: kind = "after a collision-ahead stop"
    elif jump > 0.3: kind = "the new plan moved (%.1f m) near the robot" % jump
    elif abs(ca) > 34: kind = "path bends more than 34 deg ahead"
    else: kind = "other"
    kinds[kind.split(":")[0].split(" (")[0]] = kinds.get(kind.split(":")[0].split(" (")[0], 0) + 1
    print("%s %4.1fs %+5.0f deg (%5.1f,%5.1f)  %s | angle to path point %+.0f deg, collision warnings just before %d, %.0f s into the goal, %.1f m to the goal" % (hm(t0), t1-t0+0.1, np.degrees(ang), x, y, kind, ca, ncol, since, togoal))
print("by cause:", kinds)
