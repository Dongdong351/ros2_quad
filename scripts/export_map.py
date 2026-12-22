#!/usr/bin/env python3
"""Export a GLIM dump (pose-graph mode) to a binary PLY point cloud in the map frame.

Usage: export_map.py <glim_dump_dir> <out.ply>
       export_map.py --self-test

Submaps are stored as <dump>/<NNNNNN>/points_compact.bin (float32 xyz, submap origin frame) with
T_world_origin in data.txt. Optimized per-scan LiDAR poses (for later ray casting) are already in
<dump>/traj_lidar.txt (TUM: stamp x y z qx qy qz qw); raw odometry in odom_lidar.txt.
"""
import pathlib
import sys
import tempfile

import numpy as np


def read_T_world_origin(data_txt):
    lines = [line.strip() for line in data_txt.read_text().splitlines()]
    i = lines.index("T_world_origin:")
    return np.array([[float(v) for v in lines[i + 1 + r].split()] for r in range(4)])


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
    print("self-test ok")


if __name__ == "__main__":
    if sys.argv[1:] == ["--self-test"]:
        self_test()
    elif len(sys.argv) == 3:
        export(sys.argv[1], sys.argv[2])
    else:
        raise SystemExit(__doc__)
