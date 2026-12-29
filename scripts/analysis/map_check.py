#!/usr/bin/env python3
"""Check a saved 3D map for Nav2 use: jumps in the path, tilt, doubled floor, free space along the path.

Usage: map_check.py <map_dir> <out_dir>   (writes <map>_grid.png and <map>_grid.npz into <out_dir>)
Needs: source scripts/env.sh, <map_dir>/map.ply and <map_dir>/glim_dump/traj_lidar.txt. No bag needed.
Baked in: 0.28 m (half the robot width) and 0.64 m (turning in place) as clearances, 1.0 m/s as the limit for a jump.
"""
import sys, os, time, numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../src/quad_navigation/scripts")); import grid_map_node as g
from scipy import ndimage
from scipy.spatial import cKDTree
from scipy.spatial.distance import cdist
from PIL import Image
mdir, out = sys.argv[1].rstrip("/"), sys.argv[2]; os.makedirs(out, exist_ok=True); name = os.path.basename(mdir)
p = g.read_ply(mdir + "/map.ply"); t = np.loadtxt(mdir + "/glim_dump/traj_lidar.txt"); T, q = t[:,0]-t[0,0], t[:,1:4]
print("== %s: %d points, %d poses, start %s, %.0f s" % (name, len(p), len(t), time.strftime("%H:%M:%S", time.localtime(t[0,0])), T[-1]))
seg = np.linalg.norm(np.diff(q, axis=0), axis=1); v = seg/np.maximum(np.diff(T), 1e-3)
still = np.where(np.hypot(q[:,0], q[:,1]) > 0.3)[0]
print("path %.0f m, farthest %.1f m from the start, end %.2f m from the start (height %+.2f m); stood still %.0f s at the start" % (seg.sum(), np.hypot(q[:,0],q[:,1]).max(), np.linalg.norm(q[-1,:2]), q[-1,2], T[still[0]] if len(still) else T[-1]))
print("speed while moving: median %.2f m/s, 95%% %.2f; samples faster than 1.0 m/s (jumps): %d" % (np.median(v[v>0.1]), np.percentile(v[v>0.1],95), (v>1.0).sum()))
A = np.c_[q[:,:2], np.ones(len(q))]; c, *_ = np.linalg.lstsq(A, q[:,2], rcond=None); r = q[:,2]-A@c
print("tilt of the path height: %.2f%% (%.2f deg); after removing it the height varies rms %.3f m, max %.3f m" % (100*np.hypot(c[0],c[1]), np.degrees(np.arctan(np.hypot(c[0],c[1]))), r.std(), np.abs(r).max()))
# revisits: same place (within 1 m) more than 60 s apart -> height difference
tree = cKDTree(q[:,:2]); pairs = tree.query_pairs(0.5, output_type="ndarray")
far = pairs[np.abs(T[pairs[:,0]]-T[pairs[:,1]]) > 60]
if len(far):
    dz = np.abs(q[far[:,0],2]-q[far[:,1],2])
    print("places passed twice (over 60 s apart): %d pose pairs; height difference median %.3f m, 95%% %.3f m, max %.3f m" % (len(far), np.median(dz), np.percentile(dz,95), dz.max()))
else: print("no place was passed twice (over 60 s apart)")
floor = g.fit_floor(p); h = g._height(p, floor); grid, lo = g.to_grid(p, floor); occ = grid == 100
print("grid %dx%d, occupied %d, free %d, unknown %d; floor plane slope %.2f%%" % (grid.shape[1], grid.shape[0], occ.sum(), (grid==0).sum(), (grid==-1).sum(), 100*np.hypot(*floor[4][:2])))
# floor under the path, clearance along the path
d, i = cKDTree(q[:,:2]).query(p[:,:2], distance_upper_bound=0.6); fl = np.abs(h) < 0.08; L = seg.sum()
print("floor points per m2: 0-0.3 m from the path %.0f, 0.3-0.6 m %.0f" % ((fl & (d < 0.3)).sum()/(0.6*L), (fl & (d >= 0.3) & (d < 0.6)).sum()/(0.6*L)))
cc = ((q[:,:2]-lo)/g.RES).astype(int); cc[:,0] = cc[:,0].clip(0, grid.shape[1]-1); cc[:,1] = cc[:,1].clip(0, grid.shape[0]-1)
gp = grid[cc[:,1], cc[:,0]]; dist = ndimage.distance_transform_edt(~occ)*g.RES; dp = dist[cc[:,1], cc[:,0]]
print("cells under the path: free %.1f%%, unknown %.1f%%, occupied %.1f%%; obstacle closer than 0.28 m to the path %.1f%%, closer than 0.64 m %.1f%%" % (100*(gp==0).mean(), 100*(gp==-1).mean(), 100*(gp==100).mean(), 100*(dp<0.28).mean(), 100*(dp<0.64).mean()))
# doubled floor: points 0.10-0.25 m above the floor in open floor tiles
low = (h > 0.10) & (h < 0.25); key = np.floor(p[:,:2]).astype(int)
u, inv = np.unique(key, axis=0, return_inverse=True); nlow = np.bincount(inv, low); nfl = np.bincount(inv, fl)
bad = (nfl > 100) & (nlow > 0.25*nfl)
print("1 m tiles that look like a doubled floor (many points 0.10-0.25 m above the floor): %d of %d floor tiles%s" % (bad.sum(), (nfl > 100).sum(), "; around " + ", ".join("(%d, %d)" % tuple(x) for x in u[bad][:8]) if bad.any() else ""))
lab, n = ndimage.label(occ, structure=np.ones((3,3))); size = ndimage.sum(occ, lab, range(1, n+1))
print("occupied components: %d, of 5 cells or fewer: %d" % (n, (size<=5).sum()))
img = np.full(grid.shape + (3,), 128, np.uint8); img[grid==0] = 255; img[occ] = 0
for x, y in cc[::3]: img[max(y-0,0):y+1, max(x,0):x+1] = (230, 40, 40)
Image.fromarray(img[::-1]).resize((grid.shape[1]*4, grid.shape[0]*4), Image.NEAREST).save(out + "/%s_grid.png" % name)
np.savez(out + "/%s_grid.npz" % name, grid=grid, lo=lo)
print("picture:", out + "/%s_grid.png" % name, "(red = mapping path)")
