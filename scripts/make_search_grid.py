#!/usr/bin/env python3
"""Walls-only 2D grid for the start search of saved-map localization (scripts/run_localization.sh runs this).

Usage: make_search_grid.py <map_dir|map.ply> [--lidar-height M] [--force]
       make_search_grid.py --self-test        (needs scripts/env.sh, starts no ROS node)
Writes <map_dir>/search_grid/: search_grid.yaml + .pgm, search_grid.png to look at (black = walls), generator.txt,
metadata.json. Made again only when the map or the settings below changed, or with --force.
Prints "<z_min> <z_max> <yaml>" on stdout: the same height band for the scan, relative to base_link. Messages: stderr.

A cell is occupied when the map has points BAND above the floor there: walls and pillars, not desks, people, the crane
(5.6 m) or the roof. The package's automatic grid measures from the lowest point of each cell instead, so a cell with
only roof points is occupied too.
"""
import argparse
import hashlib
import json
import pathlib
import shutil
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np

import map_viewer  # same directory; needs no ROS

PACKAGE = "lidar_localization_ros2"
URDF = map_viewer.WS / "src/quad_description/urdf/quad.urdf.xacro"
SETTINGS = {
    "band_above_floor_m": [1.5, 3.5],
    "resolution_m": 0.2,
    # Crop: at most this share of the points is left out on each side (reflections through glass), then the margin is
    # added back. A map without reflections loses nothing but a few sparse points beyond the margin.
    "crop_quantile": 0.001,
    "crop_margin_m": 2.0,
}
MIN_OCCUPIED = 200  # cells, about 40 m of wall. With fewer the search has nothing to hold on to


def log(text):
    print(f"search grid: {text}", file=sys.stderr, flush=True)


def read_ply(path):
    count, offset = map_viewer.ply_layout(path)
    xyz = np.fromfile(path, "<f4", count * 3, offset=offset).reshape(-1, 3)
    return xyz[np.isfinite(xyz).all(axis=1)]


def floor_and_crop(xyz):
    """(floor z, low xy, high xy)."""
    extent = map_viewer.map_extent(xyz) if len(xyz) else None
    if extent is None:
        raise ValueError("no floor found in the map")
    q, margin = SETTINGS["crop_quantile"], SETTINGS["crop_margin_m"]
    low, high = np.quantile(xyz[:, :2], [q, 1 - q], axis=0)
    return extent[2], (low - margin).round(1).tolist(), (high + margin).round(1).tolist()


def generate(path, identity, out):
    from ament_index_python.packages import get_package_prefix
    from PIL import Image

    start = time.monotonic()
    floor, low, high = floor_and_crop(read_ply(path))
    # The generator measures heights from one ground height only with a "route" CSV (its median z); the rows also set
    # the crop. A ground band of 100 m keeps cells where the map has no floor points, e.g. under a wall.
    route = out / "floor_and_crop.csv"
    route.write_text("position_x,position_y,position_z\n" + "".join(f"{x},{y},{floor:.3f}\n" for x, y in (low, high)))
    band = SETTINGS["band_above_floor_m"]
    command = [pathlib.Path(get_package_prefix(PACKAGE)) / "lib" / PACKAGE / "generate_occupancy_map_from_pcd",
               "--pcd", path, "--output-dir", out, "--map-name", "search_grid", "--reference-csv", route,
               "--route-padding-m", 0, "--ground-band-m", 100, "--obstacle-height-m", band[0],
               "--max-obstacle-height-m", band[1], "--inflate-radius-m", 0, "--resolution", SETTINGS["resolution_m"]]
    result = subprocess.run([str(part) for part in command], capture_output=True, text=True)
    (out / "generator.txt").write_text(result.stdout + result.stderr)
    if result.returncode:
        raise ValueError(f"the generator failed: {(result.stderr.strip().splitlines() or ['no message'])[-1]}")
    image = Image.open(out / "search_grid.pgm")
    occupied = int((np.asarray(image) == 0).sum())
    if occupied < MIN_OCCUPIED:
        raise ValueError(f"only {occupied} wall cells {band[0]}-{band[1]} m above the floor")
    image.resize((image.width * 4, image.height * 4), Image.NEAREST).save(out / "search_grid.png")
    (out / "metadata.json").write_text(json.dumps({
        "map": identity, "settings": SETTINGS, "floor_z_m": round(floor, 3), "crop_low_xy_m": low,
        "crop_high_xy_m": high, "occupied_cells": occupied, "created": time.strftime("%Y-%m-%d %H:%M:%S")}, indent=2))
    log(f"made in {time.monotonic() - start:.1f} s: floor z {floor:.2f} m, x {low[0]}..{high[0]}, y {low[1]}..{high[1]} m, "
        f"{occupied} wall cells")


def ensure(path, force=False):
    """The grid's yaml, made first when it is missing or out of date."""
    path = path.resolve()
    with open(path, "rb") as f:
        identity = {"size_bytes": path.stat().st_size, "sha256": hashlib.file_digest(f, "sha256").hexdigest()}
    grid = path.parent / "search_grid"
    try:
        old = json.loads((grid / "metadata.json").read_text())
        current = old["map"] == identity and old["settings"] == SETTINGS and (grid / "search_grid.yaml").is_file() \
            and (grid / "search_grid.pgm").is_file()
    except (OSError, ValueError, KeyError, TypeError):
        current = False
    if force or not current:
        # Made next to it and moved in when complete, so a stopped run leaves no half grid.
        with tempfile.TemporaryDirectory(prefix=".search_grid_", dir=path.parent) as tmp:
            new = pathlib.Path(tmp) / "search_grid"
            new.mkdir()
            generate(path, identity, new)
            if grid.exists():
                shutil.rmtree(grid)
            new.rename(grid)
    return grid / "search_grid.yaml"


def base_band(lidar_height):
    """The wall band relative to base_link, for a robot whose LiDAR is lidar_height above the floor."""
    origin = ET.parse(URDF).find("./joint[@name='livox_frame_joint']/origin")
    if origin is None:
        raise ValueError(f"no livox_frame_joint in {URDF}")
    base_height = lidar_height - float(origin.get("xyz").split()[2])  # shortcut: body level; tilt moves it a few cm
    return [round(z - base_height, 2) for z in SETTINGS["band_above_floor_m"]]


def self_test():
    rng = np.random.default_rng(0)
    box = lambda n, *size: np.column_stack([rng.uniform(a, b, n) for a, b in size])  # noqa: E731
    cloud = np.vstack([
        box(100_000, (0, 28), (0, 22), (-0.41, -0.39)),  # floor
        box(20_000, (0, 28), (21.8, 22), (-0.4, 5)), box(20_000, (0, 0.2), (0, 22), (-0.4, 5)),  # two walls
        box(4_000, (8, 10), (6, 8), (0.3, 0.6)),  # desk
        box(30_000, (0, 36), (0, 22), (8, 9)),  # roof with beams, reaching past the floor
        box(20, (80, 100), (80, 100), (0, 5))])  # reflections
    with tempfile.TemporaryDirectory() as tmp:
        path = pathlib.Path(tmp) / "map.ply"

        def write(xyz):
            header = ["ply", "format binary_little_endian 1.0", f"element vertex {len(xyz)}", *map_viewer.XYZ_HEADER]
            path.write_bytes("".join(f"{line}\n" for line in header).encode() + xyz.astype("<f4").tobytes())
        write(cloud)
        floor, low, high = floor_and_crop(read_ply(path))
        assert abs(floor + 0.4) < 0.03, floor
        assert max(low) <= 0 and high[0] >= 36 and high[1] >= 22 and max(high) < 45, (low, high)

        from PIL import Image
        yaml = ensure(path)
        cells = np.flipud(np.asarray(Image.open(yaml.with_suffix(".pgm"))))

        def occupied(x, y):
            return cells[int((y - low[1]) / 0.2), int((x - low[0]) / 0.2)] == 0
        assert occupied(10, 21.9) and occupied(0.1, 8), "walls"
        assert not occupied(9, 7) and not occupied(32, 8) and not occupied(10, 5), "desk, roof only, floor"
        made = yaml.stat().st_ino
        assert ensure(path).stat().st_ino == made, "made again although nothing changed"
        write(cloud[:-1])
        assert ensure(path).stat().st_ino != made, "not made again for a changed map"
        write(cloud[:100_000])
        try:
            ensure(path)
        except ValueError:
            assert yaml.is_file()  # the old grid stays, its metadata no longer matches the map
        else:
            raise AssertionError("a map without walls was accepted")
    low, high = base_band(0.45)
    assert 1.0 < low < 1.2 and abs(high - low - 2.0) < 0.011 and base_band(0.13)[0] > low
    print("self-test OK")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map", type=pathlib.Path)
    parser.add_argument("--lidar-height", type=float, default=0.45, help="LiDAR above the floor at start (0.13 lying)")
    parser.add_argument("--force", action="store_true", help="make the grid again")
    args = parser.parse_args()
    try:
        z_min, z_max = base_band(args.lidar_height)
        yaml = ensure(args.map / "map.ply" if args.map.is_dir() else args.map, args.force)
    except Exception as error:  # any reason: the caller falls back to the package's grid
        sys.exit(f"search grid: not usable ({type(error).__name__}: {error})")
    print(z_min, z_max, yaml)


if __name__ == "__main__":
    self_test() if sys.argv[1:] == ["--self-test"] else main()
