#!/usr/bin/env python3
"""Top/side PNG preview of a 3D map, without RViz.

Usage: map_preview.py <map_dir>   saved map: uses <map_dir>/map.ply (+ trajectory from glim_dump)
       map_preview.py --live <out_dir>   running SLAM: grabs /map_3d once (GLIM keeps running)
Writes map_top.png (walls 0.2-1.8 m above floor, trajectory in red) and map_side.png.
"""
import pathlib
import sys

import numpy as np
from PIL import Image

RES = 0.03  # m per pixel
# The floor the robot started on (same values as in grid_map_node.py). The map origin is the LiDAR at the start: 0.41 and
# 0.45 m above the floor standing (two real maps), 0.13-0.17 m lying. Found within START_RADIUS, then refined +-START_TOL on the whole map.
START_FLOOR, START_RADIUS, START_TOL, MIN_FLOOR_POINTS = (-0.60, -0.03), 3.0, 0.06, 100  # m, m, m, points


def read_ply(path):
    raw = pathlib.Path(path).read_bytes()
    h = raw.index(b"end_header\n") + len(b"end_header\n")
    return np.frombuffer(raw[h:], dtype="<f4").reshape(-1, 3).astype(float)


def write_ply(path, xyz):
    xyz = np.asarray(xyz, dtype="<f4")
    with open(path, "wb") as f:
        f.write(f"ply\nformat binary_little_endian 1.0\nelement vertex {len(xyz)}\n"
                "property float x\nproperty float y\nproperty float z\nend_header\n".encode())
        f.write(xyz.tobytes())


def grab_live():
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    rclpy.init()
    node = rclpy.create_node("map_preview")
    got = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(PointCloud2, "/map_3d", got.append, qos)
    for _ in range(300):  # up to 30 s; the map is latched, so it normally arrives at once
        rclpy.spin_once(node, timeout_sec=0.1)
        if got:
            break
    node.destroy_node()
    rclpy.shutdown()
    if not got:
        raise SystemExit("no /map_3d received (is SLAM running and ROS_DOMAIN_ID set? source scripts/env.sh)")
    return point_cloud2.read_points_numpy(got[0], field_names=("x", "y", "z")).astype(float)


def raster(a, b, lo, shape):
    img = np.zeros(shape)
    rows = shape[0] - 1 - ((b - lo[1]) / RES).astype(int)
    cols = ((a - lo[0]) / RES).astype(int)
    np.add.at(img, (rows, cols), 1)
    ref = np.percentile(img[img > 0], 99) if (img > 0).any() else 1
    return 255 - (255 * np.clip(np.log1p(img) / np.log1p(ref), 0, 1)).astype(np.uint8)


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


def render(p, traj, out_dir):
    near = (np.linalg.norm(p[:, :2], axis=1) < 30) & (np.abs(p[:, 2]) < 5)  # drop far reflections
    p = p[near]
    floor, densest = base_floor(p)
    if floor != densest:
        print(f"floor z {floor:.2f} m (where the robot started); the densest layer of the map, z {densest:.2f} m, is NOT used")
    views = {
        "map_top.png": (p[:, 0], p[:, 1], (p[:, 2] > floor + 0.2) & (p[:, 2] < floor + 1.8), (0, 1)),
        "map_side.png": (p[:, 0], p[:, 2], np.ones(len(p), bool), (0, 2)),
    }
    for name, (a, b, sel, axes) in views.items():
        lo = np.array([a.min(), b.min()]) - 0.1
        shape = (int((b.max() - lo[1]) / RES) + 3, int((a.max() - lo[0]) / RES) + 3)
        rgb = np.repeat(raster(a[sel], b[sel], lo, shape)[..., None], 3, axis=2)
        if traj is not None:
            ta, tb = traj[:, axes[0]], traj[:, axes[1]]
            r = np.clip(shape[0] - 1 - ((tb - lo[1]) / RES).astype(int), 0, shape[0] - 1)
            c = np.clip(((ta - lo[0]) / RES).astype(int), 0, shape[1] - 1)
            rgb[r, c] = (220, 0, 0)
        Image.fromarray(rgb).save(out_dir / name)
        print(f"{out_dir / name}  {shape[1]}x{shape[0]} px, {RES * 100:.0f} cm/px")
    print(f"points {len(p)} (within 30 m), floor z = {floor:.2f} m, extent x {p[:, 0].min():.1f}..{p[:, 0].max():.1f}, "
          f"y {p[:, 1].min():.1f}..{p[:, 1].max():.1f} m")


def main():
    if len(sys.argv) == 3 and sys.argv[1] == "--live":
        out = pathlib.Path(sys.argv[2])
        out.mkdir(parents=True, exist_ok=True)
        p = grab_live()
        write_ply(out / "map_live.ply", p)
        render(p, None, out)
    elif len(sys.argv) == 2:
        out = pathlib.Path(sys.argv[1])
        traj_file = out / "glim_dump" / "traj_lidar.txt"
        traj = np.loadtxt(traj_file)[:, 1:4] if traj_file.exists() else None
        render(read_ply(out / "map.ply"), traj, out)
    else:
        raise SystemExit(__doc__)


if __name__ == "__main__":
    main()
