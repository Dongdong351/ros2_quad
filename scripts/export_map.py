#!/usr/bin/env python3
"""Export a GLIM dump (pose-graph mode) to a binary PLY point cloud in the map frame.

Usage: export_map.py <glim_dump_dir> <out.ply>
       export_map.py --self-test

Submaps are stored as <dump>/<NNNNNN>/points_compact.bin (float32 xyz, submap origin frame) with
T_world_origin in data.txt. Optimized per-scan LiDAR poses (for later ray casting) are already in
<dump>/traj_lidar.txt (TUM: stamp x y z qx qy qz qw); raw odometry in odom_lidar.txt.

Points inside the space the robot walked through are dropped (the LiDAR sees the robot's own legs):
within BODY_RADIUS of a trajectory pose horizontally, between floor + BODY_MARGIN and LiDAR + BODY_MARGIN.
"""
import pathlib
import sys
import tempfile

import numpy as np
from scipy.spatial import cKDTree

BODY_RADIUS = 0.30  # m, horizontal radius of the space the robot body swept
BODY_MARGIN = 0.10  # m, the swept band starts this far above the floor and ends this far above the LiDAR
FLOOR_RADIUS = 1.0  # m, the floor under the LiDAR is looked for from BODY_RADIUS (no legs there) to this far from the path
LIDAR_HEIGHT = 0.03, 0.60  # m, possible LiDAR heights above the floor: 0.41 and 0.45 standing (two real maps), 0.13-0.17 lying


def read_T_world_origin(data_txt):
    lines = [line.strip() for line in data_txt.read_text().splitlines()]
    i = lines.index("T_world_origin:")
    return np.array([[float(v) for v in lines[i + 1 + r].split()] for r in range(4)])


def remove_body_space(xyz, traj):
    """Drop points inside the space the robot walked through. traj: N x 3 LiDAR positions."""
    d, i = cKDTree(traj[:, :2]).query(xyz[:, :2], distance_upper_bound=FLOOR_RADIUS)
    z = traj[np.where(np.isfinite(d), i, 0), 2]
    # The floor is the densest layer below the nearest pose. Measured from the pose, not from one floor z: maps come out tilted.
    # shortcut: one LiDAR height for the whole run (robot standing); while it lies down floor points
    # within BODY_RADIUS are removed too. Upgrade: take the densest layer per pose.
    hist, edges = np.histogram((z - xyz[:, 2])[(d > BODY_RADIUS) & (d <= FLOOR_RADIUS)], bins=np.arange(*LIDAR_HEIGHT, 0.02))
    h = edges[hist.argmax()] + 0.01 if hist.any() else LIDAR_HEIGHT[1]  # no floor seen beside the path: none to keep under it
    inside = (d <= BODY_RADIUS) & (xyz[:, 2] > z - h + BODY_MARGIN) & (xyz[:, 2] < z + BODY_MARGIN)
    print(f"removed {inside.sum()} points inside the walked space (lidar {h:.2f} m above floor)")
    return xyz[~inside]


def export(dump, out):
    dump, out = pathlib.Path(dump), pathlib.Path(out)
    clouds = []
    for sub in sorted(p for p in dump.iterdir() if p.is_dir() and p.name.isdigit()):
        pts = np.fromfile(sub / "points_compact.bin", dtype=np.float32).reshape(-1, 3).astype(np.float64)
        T = read_T_world_origin(sub / "data.txt")
        clouds.append(pts @ T[:3, :3].T + T[:3, 3])
    if not clouds:
        raise SystemExit(f"no submaps in {dump}")
    xyz = np.concatenate(clouds).astype(np.float32)
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    traj_file = dump / "traj_lidar.txt"
    traj = np.loadtxt(traj_file, ndmin=2) if traj_file.exists() and traj_file.stat().st_size else np.empty((0, 8))
    if len(traj):
        xyz = remove_body_space(xyz, traj[:, 1:4])
    else:
        print(f"no {traj_file}: walked space not removed")
    with open(out, "wb") as f:
        f.write(f"ply\nformat binary_little_endian 1.0\ncomment GLIM map frame, from {dump}\n"
                f"element vertex {len(xyz)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n".encode())
        f.write(xyz.astype("<f4").tobytes())
    print(f"{out}: {len(xyz)} points from {len(clouds)} submaps")
    return xyz


def self_test():
    with tempfile.TemporaryDirectory() as d:
        sub = pathlib.Path(d, "000000")
        sub.mkdir()
        np.array([[1, 0, 0], [0, 2, 0]], dtype=np.float32).tofile(sub / "points_compact.bin")
        # 90 deg yaw + translation (10, 0, 1)
        sub.joinpath("data.txt").write_text(
            "id: 0\nT_world_origin: \n0 -1 0 10\n1 0 0 0\n0 0 1 1\n0 0 0 1\nT_origin_endpoint_L: \n")
        xyz = export(d, pathlib.Path(d, "m.ply"))
        assert np.allclose(xyz, [[10, 1, 1], [8, 0, 1]]), xyz
        raw = pathlib.Path(d, "m.ply").read_bytes()
        assert raw.endswith(np.array([[10, 1, 1], [8, 0, 1]], "<f4").tobytes())
        # walked space: LiDAR 0.5 m above the floor (z=0), path along x from 0 to 2
        np.savetxt(pathlib.Path(d, "traj_lidar.txt"), [[k, x, 0, 0.5, 0, 0, 0, 1] for k, x in enumerate(np.arange(0, 2.01, 0.1))])
        sub.joinpath("data.txt").write_text(
            "id: 0\nT_world_origin: \n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\nT_origin_endpoint_L: \n")
        g = np.mgrid[-1:3:0.1, -1:2:0.1].reshape(2, -1).T
        floor = np.c_[g, np.zeros(len(g))]
        band_on_path = [[0.5, 0.1, 0.3], [1.0, 0, 0.5], [1.5, -0.1, 0.15]]
        kept = [[1.0, 0, 2.0], [0.5, 0, 0.05], [1.0, 1.0, 0.3], [1.0, 0, 0.65]]  # ceiling, floor, 1 m away, above LiDAR
        np.array(np.r_[floor, band_on_path, kept], np.float32).tofile(sub / "points_compact.bin")
        xyz = export(d, pathlib.Path(d, "m.ply"))
        assert len(xyz) == len(floor) + len(kept), len(xyz)
        assert np.allclose(xyz[-len(kept):], kept)
        # tilted map: path and floor rise 1.5 % over 60 m; the floor under the path stays, the leg points go
        x = np.arange(0, 60, 0.1)
        g = np.mgrid[0:60:0.1, -1:1:0.1].reshape(2, -1).T
        floor = np.c_[g, 0.015 * g[:, 0] - 0.45]
        legs = np.c_[x, np.full(len(x), 0.1), 0.015 * x - 0.25]
        xyz = remove_body_space(np.r_[floor, legs], np.c_[x, 0 * x, 0.015 * x])
        assert len(xyz) == len(floor) and np.allclose(xyz, floor), (len(xyz), len(floor))
    print("self-test ok")


if __name__ == "__main__":
    if sys.argv[1:] == ["--self-test"]:
        self_test()
    elif len(sys.argv) == 3:
        export(sys.argv[1], sys.argv[2])
    else:
        raise SystemExit(__doc__)
