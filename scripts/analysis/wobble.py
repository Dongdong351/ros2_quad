#!/usr/bin/env python3
"""How straight did Nav2 drive: turn-command oscillation, plan changes, distance from the plan (read only).

Usage: wobble.py <bag_dir>
Needs: source scripts/env.sh, and <bag_dir>/summary.pkl: run nav_report.py on the same bag first.
Baked in: full speed 0.40 m/s (the "share at full 0.40" number is wrong for runs at another speed), commands at 10 Hz, plan points 5 cm apart.
"""
import sys, time, pickle, numpy as np
sys.path.insert(0, __import__("os").path.dirname(__file__)); import rawbag as rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
d = sys.argv[1]; S = pickle.load(open(d + "/summary.pkl", "rb")); pose, cmd, raw = S["pose"], S["cmd"], S["raw"]
hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t))
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=d, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(rosbag2_py.StorageFilter(topics=["/plan", "/odom"]))
plans, odom = [], []
while r.has_next():
    name, data, t = r.read_next(); m = deserialize_message(data, types[name]); t *= 1e-9
    if name == "/plan": plans.append((t, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses])))
    else: odom.append((t, m.twist.twist.linear.x, m.twist.twist.linear.y, m.twist.twist.angular.z))
odom = np.array(odom)
mv = (np.abs(raw[:,1]) > 0.05) | (np.abs(raw[:,3]) > 0.05)
print("Nav2 commands %d (%.1f Hz), moving %.0f s" % (len(raw), len(raw)/(raw[-1,0]-raw[0,0]), mv.sum()/10))
w, v = raw[:,3], raw[:,1]
fwd = v > 0.15; spin = (np.abs(v) < 0.05) & (np.abs(w) > 0.1)
print("share of moving time: driving forward %.0f%%, turning in place %.0f%%, other %.0f%%" % (100*fwd[mv].mean(), 100*spin[mv].mean(), 100*(~fwd & ~spin)[mv].mean()))
print("forward speed while driving: median %.2f m/s, share at full 0.40: %.0f%%, share below 0.25: %.0f%%" % (np.median(v[fwd]), 100*(v[fwd] > 0.38).mean(), 100*(v[fwd] < 0.25).mean()))
# turn command sign flips while driving forward: each flip pair is one left-right wiggle
s = np.sign(np.where(np.abs(w) > 0.08, w, 0))
idx = np.where(fwd & (s != 0))[0]; flips = [idx[i] for i in range(1, len(idx)) if s[idx[i]] != s[idx[i-1]] and raw[idx[i],0]-raw[idx[i-1],0] < 2.0]
print("while driving forward: |turn command| median %.2f rad/s, 90%% %.2f; left-right sign flips %d in %.0f s (one every %.1f s)" % (np.median(np.abs(w[fwd])), np.percentile(np.abs(w[fwd]), 90), len(flips), fwd.sum()/10, fwd.sum()/10/max(len(flips),1)))
# turn-in-place episodes
ep, cur = [], None
for i in range(len(raw)):
    if spin[i]:
        if cur is None: cur = [raw[i,0], raw[i,0], np.sign(w[i]), 0]
        cur[1] = raw[i,0]
        if np.sign(w[i]) != cur[2]: cur[3] += 1; cur[2] = np.sign(w[i])
    elif cur is not None and raw[i,0] - cur[1] > 0.5:
        ep.append(cur); cur = None
if cur: ep.append(cur)
dur = np.array([e[1]-e[0] for e in ep]) if ep else np.array([0.0])
print("turn-in-place episodes: %d, total %.0f s, median %.1f s, longest %.1f s; episodes that changed direction mid-turn: %d" % (len(ep), dur.sum(), np.median(dur), dur.max(), sum(1 for e in ep if e[3] > 0)))
# plans
print("plans received %d (%.2f Hz while moving)" % (len(plans), len(plans)/max(mv.sum()/10, 1)))
ch = []
for (t0, a), (t1, b) in zip(plans[:-1], plans[1:]):
    if len(a) < 5 or len(b) < 5 or t1 - t0 > 3 or np.linalg.norm(a[-1]-b[-1]) > 0.3: continue   # same goal only
    n = min(len(a), len(b), 60)                      # the next ~3 m of both plans
    # distance from each of the first points of the new plan to the old plan
    dd = np.min(np.linalg.norm(b[:n, None, :] - a[None, :, :], axis=2), axis=1)
    ch.append((t1, dd.max()))
ch = np.array(ch)
if len(ch): print("change of the next 3 m between replans (same goal): median %.2f m, 90%% %.2f m, max %.2f m; replans moving the near path by more than 0.2 m: %d of %d (%.0f%%)" % (np.median(ch[:,1]), np.percentile(ch[:,1],90), ch[:,1].max(), (ch[:,1]>0.2).sum(), len(ch), 100*(ch[:,1]>0.2).mean()))
# sharpest corner inside the first 3 m of each plan
turn = []
for t, a in plans:
    if len(a) < 12: continue
    seg = np.diff(a[:60:3], axis=0); ang = np.unwrap(np.arctan2(seg[:,1], seg[:,0])); turn.append(np.degrees(np.abs(np.diff(ang)).max()) if len(ang) > 1 else 0)
print("sharpest bend in the next 3 m of a plan (15 cm steps): median %.0f deg, 90%% %.0f deg" % (np.median(turn), np.percentile(turn, 90)))
# distance of the robot from the current plan
dev = []
for t, a in plans:
    i = min(np.searchsorted(pose[:,0], t), len(pose)-1); dev.append(np.min(np.linalg.norm(a - pose[i,1:3], axis=1)))
print("robot's distance from the plan at each replan: median %.2f m, 90%% %.2f m, max %.2f m (the pose is base_link, the body centre)" % (np.median(dev), np.percentile(dev,90), np.max(dev)))
# measured yaw rate vs command while driving
if len(odom):
    j = np.searchsorted(odom[:,0], raw[fwd,0]).clip(0, len(odom)-1)
    print("measured (GLIM odometry) while driving forward: speed median %.2f m/s; yaw rate std %.2f rad/s vs command std %.2f" % (np.median(np.hypot(odom[j,1], odom[j,2])), odom[j,3].std(), w[fwd].std()))
# heading wobble: pose yaw detrended over 3 s windows while driving forward
yaw = np.unwrap(pose[:,3]); tp = pose[:,0]
k = np.searchsorted(tp, raw[fwd,0]).clip(0, len(tp)-1)
tt, yy = tp[k], yaw[k]
res = []
for a in range(0, len(tt)-30, 30):
    seg_t, seg_y = tt[a:a+30], yy[a:a+30]
    if seg_t[-1]-seg_t[0] > 4: continue
    c = np.polyfit(seg_t-seg_t[0], seg_y, 1); res.append(np.degrees(np.ptp(seg_y - np.polyval(c, seg_t-seg_t[0]))))
if res: print("heading wobble while driving forward (peak-to-peak around the trend, 3 s windows): median %.1f deg, 90%% %.1f deg, max %.1f deg" % (np.median(res), np.percentile(res,90), np.max(res)))
