#!/usr/bin/env python3
"""Open-loop estimate: the turn command pure pursuit would give on the recorded poses and plans, for several lookahead distances.

Usage: lookahead_sim.py <bag_dir>
Needs: source scripts/env.sh, and <bag_dir>/summary.pkl: run nav_report.py on the same bag first.
Baked in: speed 0.40 m/s and turn-in-place angle 0.6 rad (compare with nav2.yaml), commands at 10 Hz.
"""
import sys, os, pickle, numpy as np
sys.path.insert(0, os.path.dirname(__file__)); import rawbag
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
d = sys.argv[1]; S = pickle.load(open(d + "/summary.pkl", "rb")); pose, raw = S["pose"], S["raw"]
r = rawbag.SequentialReader(); r.open(d); types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(["/plan"]); plans = []
while r.has_next():
    name, data, t = r.read_next(); m = deserialize_message(data, types[name])
    plans.append((t*1e-9, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])))
PT = np.array([p[0] for p in plans])
fwd = raw[:,1] > 0.15
ticks = raw[fwd, 0]
def smooth(a, n):
    if n <= 0 or len(a) < 5: return a
    b = a.copy()
    for _ in range(n): b[1:-1] = 0.25*b[:-2] + 0.5*b[1:-1] + 0.25*b[2:]
    return b
def run(L, every=1, sm=0):
    w = np.full(len(ticks), np.nan); spin = 0
    for k, t in enumerate(ticks):
        j = np.searchsorted(PT, t) - 1
        if j < 0: continue
        j -= j % every                               # replan only every N-th plan
        a = smooth(plans[j][1], sm)
        if len(a) < 3: continue
        i = min(np.searchsorted(pose[:,0], t), len(pose)-1); x, y, yaw = pose[i,1:]
        dist = np.hypot(a[:,0]-x, a[:,1]-y); c = dist.argmin()
        far = np.where(dist[c:] >= L)[0]
        q = a[c + far[0]] if len(far) else a[-1]
        alpha = (np.arctan2(q[1]-y, q[0]-x) - yaw + np.pi) % (2*np.pi) - np.pi
        if abs(alpha) > 0.6: spin += 1               # rotate_to_heading_min_angle
        w[k] = 2 * 0.40 * np.sin(alpha) / max(np.hypot(q[0]-x, q[1]-y), 0.2)
    ok = np.isfinite(w); ww = w[ok]; tt = ticks[ok]
    s = np.sign(np.where(np.abs(ww) > 0.08, ww, 0)); idx = np.where(s != 0)[0]
    flips = sum(1 for a, b in zip(idx[:-1], idx[1:]) if s[a] != s[b] and tt[b]-tt[a] < 2.0)
    return np.median(np.abs(ww)), np.percentile(np.abs(ww), 90), ww.std(), ok.sum()/10/max(flips, 1), 100*spin/ok.sum()
print("recorded command while driving forward: |turn| median %.2f, 90%% %.2f, std %.2f rad/s" % (np.median(np.abs(raw[fwd,3])), np.percentile(np.abs(raw[fwd,3]), 90), raw[fwd,3].std()))
print("lookahead  replan  smooth | |turn| median  90%%   std   | one left-right flip every | would turn in place")
for L, every, sm in ((0.6,1,0), (0.9,1,0), (1.2,1,0), (1.5,1,0), (0.6,1,10), (1.2,1,10), (0.6,3,0), (1.2,3,0), (1.2,3,10)):
    a, b, c, f, sp = run(L, every, sm)
    print("  %.1f m    1/%d    %-5s  |   %.2f       %.2f   %.2f  |   %4.1f s                 |  %.1f%% of ticks" % (L, every, "yes" if sm else "no", a, b, c, f, sp))
