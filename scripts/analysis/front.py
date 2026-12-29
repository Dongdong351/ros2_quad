#!/usr/bin/env python3
"""What lay straight ahead of the robot at each collision warning: LiDAR points or depth camera points.

Usage: front.py <bag_dir> [HH:MM:SS HH:MM:SS]   (optional: also report one time window)
Needs: source scripts/env.sh, and <bag_dir>/summary.pkl: run nav_report.py on the same bag first.
Baked in: "straight ahead" is 0.55-1.5 m in front of base_link (the body centre) and 0.33 m to each side.
"""
import sys, os, time, pickle, collections, numpy as np
sys.path.insert(0, os.path.dirname(__file__)); import rawbag
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs_py import point_cloud2
d = sys.argv[1]; S = pickle.load(open(d + "/summary.pkl", "rb")); pose = S["pose"]
hm = lambda t: time.strftime("%H:%M:%S", time.localtime(t))
col = np.array([t for t, lvl, n, msg in S["log"] if "collision ahead" in msg])
stale = [(t, n, msg) for t, lvl, n, msg in S["log"] if "has not been updated" in msg]
print("depth/scan buffer stale warnings: %d" % len(stale))
b = collections.Counter((int(t)//10*10, n.split(".")[0], msg.split(" observation")[0][4:]) for t, n, msg in stale)
for (k, n, src), v in sorted(b.items()): print("   %s x%-3d %s %s (%s)" % (hm(k), v, n, src, max(m for t, nn, m in stale if int(t)//10*10 == k)[-60:-37]))
r = rawbag.SequentialReader(); r.open(d)
types = {t.name: get_message(t.type) for t in r.get_all_topics_and_types()}
r.set_filter(["/nav/depth_obstacle_points", "/nav/obstacle_points"])
out = {"/nav/depth_obstacle_points": [], "/nav/obstacle_points": []}
while r.has_next():
    name, data, t = r.read_next(); t *= 1e-9; m = deserialize_message(data, types[name])
    p = point_cloud2.read_points_numpy(m, field_names=("x","y","z")).astype(float) if m.width*m.height else np.zeros((0,3))
    i = min(np.searchsorted(pose[:,0], t), len(pose)-1); x, y, yaw = pose[i,1:]
    dx, dy = p[:,0]-x, p[:,1]-y; c, s = np.cos(yaw), np.sin(yaw); fx, fy = c*dx+s*dy, -s*dx+c*dy
    a = (fx > 0.55) & (fx < 1.5) & (np.abs(fy) < 0.33)
    out[name].append((t, a.sum(), fx[a].min() if a.any() else np.nan, np.median(fy[a]) if a.any() else np.nan, len(p), np.median(p[a,2]) if a.any() else np.nan))
res = {k: np.array(v) for k, v in out.items()}
for name, R in res.items():
    T = R[:,0]; near = np.array([np.abs(col - t).min() < 0.25 for t in T]); g = np.diff(T)
    print("%s: %d clouds, %.1f Hz, longest gap %.1f s at %s, points per cloud median %d" % (name.split("/")[-1], len(R), len(R)/(T[-1]-T[0]), g.max(), hm(T[g.argmax()]), np.median(R[:,4])))
    print("   straight ahead (0.55-1.5 m, +-0.33 m): at warnings %.0f%% of clouds (median %d points, nearest %.2f m); other times %.0f%%" % (100*(R[near,1]>0).mean(), np.nanmedian(R[near & (R[:,1]>0),1]) if (near & (R[:,1]>0)).any() else 0, np.nanmedian(R[near,2]), 100*(R[~near,1]>0).mean()))
D, L = res["/nav/depth_obstacle_points"], res["/nav/obstacle_points"]
j = np.searchsorted(L[:,0], D[:,0]).clip(0, len(L)-1); nd = np.array([np.abs(col - t).min() < 0.25 for t in D[:,0]])
dep, lid = D[nd,1] > 0, L[j[nd],1] > 0
print("at warnings, points straight ahead from: depth only %.0f%%, LiDAR only %.0f%%, both %.0f%%, neither %.0f%%" % (100*(dep&~lid).mean(), 100*(~dep&lid).mean(), 100*(dep&lid).mean(), 100*(~dep&~lid).mean()))
if len(sys.argv) > 3:
    w = np.array([sys.argv[2] <= hm(t) <= sys.argv[3] for t in D[:,0]])
    print("window %s-%s: depth clouds %d, with points ahead %.0f%% (median %d points, nearest %.2f m, sideways %.2f m, map z %.2f); LiDAR ahead %.0f%% (nearest %.2f m)" % (sys.argv[2], sys.argv[3], w.sum(), 100*(D[w,1]>0).mean(), np.nanmedian(D[w & (D[:,1]>0),1]) if (w & (D[:,1]>0)).any() else 0, np.nanmedian(D[w,2]), np.nanmedian(D[w,3]), np.nanmedian(D[w,5]), 100*(L[j[w],1]>0).mean(), np.nanmedian(L[j[w],2])))
