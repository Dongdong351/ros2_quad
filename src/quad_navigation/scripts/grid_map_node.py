#!/usr/bin/env python3
"""3D SLAM 출력을 Nav2가 쓰는 2D 입력으로 바꾼다.

  /map_3d (GLIM 전역 지도)                → /map (OccupancyGrid, 정적 지도)
  /glim_ros/aligned_points_corrected (현재 스캔) → /nav/obstacle_points (장애물 높이 구간의 점만)
  /nav/depth/points (RealSense 뎁스, depth_obstacles.launch.py) → /nav/depth_obstacle_points (같은 높이 구간)

바닥 위 BAND 높이 구간에 점이 있는 칸은 장애물, 바닥 점만 있는 칸은 빈 공간, 나머지는 미확인이다.
장애물 칸 중 둘레에 받쳐 주는 점이 거의 없는 작은 무리(반사 잡음, 바닥 잡음)와 기둥에 붙은 성긴 가시는 지운다(_stray, _spurs).
바닥은 로봇이 지도 작성을 시작한 면이고(base_floor), 그보다 0.3 m 넘게 낮은 바닥(무대 아래)과 그 둘레 4 m의 미확인 칸은 장애물이다.
바닥 높이는 출발한 바닥에서 넓혀 가며 맞춘 기운 평면(floor_plane)의 ±0.3 m 안에서 1 m 타일마다 따로 잡는다
(지도가 1.5%까지 기울어 60 m 밖의 바닥은 0.6 m 넘게 높다. 전역 상수 하나로는 먼 바닥이 장애물로 찍힌다).

저장 지도 위치 추정(scripts/run_localization.sh) 중에는 /map_3d 대신 위치 추정기가 불러온 /initial_map을 쓰고,
GLIM 오도메트리 좌표(odom)로 나오는 스캔을 TF로 map 좌표로 옮긴 뒤 같은 처리를 한다.
apply_map_changes:=true면 map_change_node.py가 알린 변화(/quad_map_changes/removed, added)를 /map에 반영한다.

  grid_map_node.py                      ROS 노드로 실행
  grid_map_node.py --ply map.ply out.png   저장된 지도를 격자 그림으로 (ROS 없이)
  grid_map_node.py --self-test
"""
import runpy
import sys
import time
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation, convolve, distance_transform_edt, find_objects, label, maximum_filter

RES = 0.10           # m, 격자 한 칸. GLIM 지도 점 간격(0.2 m)보다 잘게 나눠도 얻는 것이 없다
TILE = 1.0           # m, 바닥 높이를 따로 잡는 타일
BAND = (0.15, 0.80)  # m, 바닥 위 이 구간의 점이 장애물. 로봇 키(약 0.5 m)보다 높은 것은 지나갈 수 있다
MIN_SUPPORT = 6      # 장애물 칸을 믿으려면 둘레 5x5칸(0.5 m)에 점이 이만큼 있어야 한다. 5면 기둥 사이 잡음이 남고 7이면 유리벽 줄이 열린다
SUPPORT_TOP = 0.95   # m, 그 점은 바닥 위 이 높이까지 센다. 유리벽의 가로대(0.82~0.95 m)는 BAND에 점 한둘만 걸쳐 잡음처럼 보인다
MIN_GROUP = 10       # 장애물 칸이 이만큼 붙어 있으면 점이 적어도 지우지 않는다. MIN_DROP_CELLS보다 크면 아래층 바닥이 지워진다
SPUR_SUPPORT = 0.2   # 둘레 점이 0.5 m 안의 가장 촘촘한 곳의 이 비율보다 적은 칸은 물체 가장자리의 번짐일 수 있다. 0.15면 기둥 사이가 1.6 m로 남는다
MAX_SPUR_SUPPORT = 50  # 그러면서 5x5칸의 점이 이보다 적어야 가시다. 낮아도 점이 많은 물건(문턱)은 옆 물건이 더 촘촘해도 깎지 않는다
SPUR_REACH = 7       # 칸. 0.7 m 안에 다른 물체가 있는 가시는 남긴다: 0.6 m(costmap 내접 반경 0.28 m의 두 배 남짓)보다 넓은 틈만 넓어지고 막힌 틈은 열리지 않는다
FLOOR_TOL = 0.08     # m, 바닥 점으로 보는 두께
MIN_TILE_POINTS = 20
START_FLOOR = (-0.60, -0.03)  # m, 출발한 바닥의 높이 구간. 원점인 LiDAR는 서면 0.41, 0.45(실제 지도 둘), 엎드리면 0.13~0.17 높이다.
                              # 0.60은 여유를 둔 값이고, 서서 출발하면 0.6 m 아래층 바닥(-1.0 이하)은 들어오지 않는다
START_RADIUS = 3.0   # m, 출발한 바닥은 지도 원점에서 이 안의 점으로만 찾는다. 멀리 있는 탁자 상판은 무대보다 넓을 수 있다
START_TOL = 0.06     # m, 찾은 높이의 이 안에서 지도 전체의 가장 촘촘한 층을 쓴다(출발한 곳의 바닥이 2 cm 낮은 지도가 있다)
PLANE_BAND = 0.10    # m, 바닥 평면을 맞출 때 쓰는 점의 범위. 바닥보다 0.12~0.15 m 높은 탁자 상판이 평면을 끌어올리지 않게 한다
MAX_SLOPE = 0.03     # 바닥 평면의 기울기 한계. 실제 지도는 1.5%까지였다. 넘으면 잘못 맞춘 것으로 보고 수평으로 둔다
MIN_PLANE_TILES = 10  # 바닥 타일이 이보다 적으면 기울기를 믿지 않는다
MIN_FLOOR_POINTS = 100  # 2 cm 층에 점이 이만큼은 있어야 바닥으로 본다. 더 적으면 책상 상판 같은 것일 수 있다
DROP = 0.3           # m, 바닥보다 이만큼 넘게 낮은 점은 다른 층의 바닥(무대 아래)이다. 타일 바닥을 잡는 범위(바닥 평면 ±0.3 m)와 같다
MIN_DROP_POINTS = 3  # 칸에 낮은 점이 이만큼 있어야 낮은 곳으로 본다. 바닥 반사로 생긴 점 하나둘은 뺀다
MIN_DROP_CELLS = 10  # 낮은 칸이 이만큼 붙어 있어야 아래층 바닥이다. 더 작은 무리는 반사 잡음으로 보고 무시한다
DROP_CLOSE = 4.0     # m, 아래층 바닥에서 이 안의 미확인 칸은 막는다
MIN_PERIOD = 0.2     # s, 입력마다 초당 5번까지만 처리. Nav2 지역 costmap이 5 Hz로 갱신하며 최신 관측만 쓴다(nav2.yaml)
CHANGE_VOXEL = 0.2   # m, map_change_node.py의 VOXEL과 같아야 한다 (self-test가 확인한다)
CHANGE_FLOOR = 0.2   # m, map_change_node.py의 FLOOR_H와 같아야 한다. 감지는 이 높이까지를 바닥으로 보아 없어졌다고 알리지 않는다
MIN_RANGE = 0.6      # m, LiDAR에서 이보다 가까운 점은 로봇 자신의 몸과 다리다. map_change_node.py의 MIN_RANGE와 같아야 한다
NEAR_DEPTH = 1.2     # m, 햇빛이 만든 가짜 뎁스를 이 안에서만 거른다(정면 1.5 m 안의 점은 렌즈에서 1.0 m 안). 더 먼 점은 늘 그대로 낸다
MIN_BLOB = 20        # 화소(160x120), 그 안에서 이보다 작은 무리는 버린다. 가짜는 99%가 20 미만, 0.7 m 앞의 3 cm 기둥은 440이다
CHANGE_PERIOD = 5.0  # s, 변화를 반영한 /map은 이보다 자주 내지 않는다


def due(next_due, now):
    """처리할 차례면 다음 예정 시각, 건너뛸 메시지면 None. 출력은 min(입력, 5 Hz)이다.

    마지막 처리 시각이 아니라 예정 시각에 주기를 더해, 8~9 Hz 입력도 4 Hz로 떨어지지 않고 5 Hz가 나온다.
    0.02 s는 지터 여유다. max는 입력이 끊겼다 돌아올 때 밀린 몫을 몰아서 처리하지 않게 한다."""
    if now < next_due - 0.02:
        return None
    return max(next_due + MIN_PERIOD, now)


def base_floor(p):
    """(바닥 z, 지도 전체에서 가장 촘촘한 층의 z). 바닥은 출발한 곳 둘레에서 찾은 층이고(높이는 지도
    전체로 다듬는다), 없으면 전체에서 가장 촘촘한 층이다. 무대에서는 아래 홀 바닥과 탁자 상판이 더 넓다.
    map_change_node.py, scripts/의 map_viewer.py, export_map.py, map_preview.py에 같은 함수가 있다: 함께 고친다."""
    edges = np.arange(-3, 1, 0.02)
    hist, z = np.histogram(p[:, 2], bins=edges)[0], edges[:-1] + 0.01
    near = np.histogram(p[np.hypot(p[:, 0], p[:, 1]) <= START_RADIUS, 2], bins=edges)[0]
    near[(edges[:-1] < START_FLOOR[0] - 0.001) | (edges[1:] > START_FLOOR[1])] = 0
    densest = best = hist.argmax()
    if near.max() >= MIN_FLOOR_POINTS:
        best = np.where(np.abs(z - z[near.argmax()]) < START_TOL + 0.001, hist, 0).argmax()
    return z[best], z[densest]


def floor_plane(p, base):
    """출발한 바닥을 따라가는 평면 z = a x + b y + c의 (a, b, c). 출발점 둘레에서 맞춘 평면을 1.5배씩 넓히며 다시
    맞춘다: 가까운 곳의 기울기로 다음 고리의 바닥 높이를 예측한다. 무대처럼 아래층 바닥이 더 넓으면 수평(z = base)이다.
    map_change_node.py에 같은 함수가 있다: 함께 고친다."""
    r = np.hypot(p[:, 0], p[:, 1])
    near = p[:, 2] - base < 0.3 + MAX_SLOPE * r
    r, q = r[near], np.c_[p[near, :2], np.ones(near.sum()), p[near, 2]]
    _, tile = np.unique(_tile_key(q), return_inverse=True)
    flat = plane = np.array([0.0, 0.0, base])
    radius = 2 * START_RADIUS
    while True:
        for _ in range(3):
            on = (r < radius) & (np.abs(q[:, 3] - q[:, :3] @ plane) < PLANE_BAND)
            count = np.bincount(tile[on])
            ok = count >= MIN_TILE_POINTS
            if ok.sum() < MIN_PLANE_TILES:
                return plane
            # 타일마다 평균 하나: 점이 몰린 출발점 둘레가 기울기를 정하지 않게 한다
            mean = np.stack([np.bincount(tile[on], q[on, k])[ok] for k in range(4)], axis=1) / count[ok, None]
            plane = np.linalg.lstsq(mean[:, :3], mean[:, 3], rcond=None)[0]
            if np.hypot(*plane[:2]) > MAX_SLOPE:
                return flat
        # 아래층 바닥이 더 넓으면 무대다. 높이가 비슷한 홀의 물건이 평면을 기울여 먼 홀 바닥을 끌어들이므로 수평으로 둔다
        below = (r < radius) & (q[:, 3] - q[:, :3] @ plane < -0.3)
        if (np.bincount(tile[below]) >= MIN_TILE_POINTS).sum() > ok.sum():
            return flat
        if radius > r.max():
            return plane
        radius *= 1.5


def fit_floor(p):
    """(전역 바닥 z, 정렬된 타일 키, 타일별 바닥 z, 전체에서 가장 촘촘한 층의 z, 바닥 평면)."""
    base, densest = base_floor(p)
    plane = floor_plane(p, base)
    low = p[np.abs(p[:, 2] - p[:, :2] @ plane[:2] - plane[2]) < 0.3]
    key = _tile_key(low[:, :2])
    order = np.lexsort((low[:, 2], key))
    key, z = key[order], low[order, 2]
    tiles, start, count = np.unique(key, return_index=True, return_counts=True)
    ok = count >= MIN_TILE_POINTS
    # 20 백분위: 타일에 섞인 벽 아랫부분과 낮은 물체가 바닥 값을 끌어올리지 않게 한다
    return base, tiles[ok], z[start[ok] + (count[ok] * 0.2).astype(int)], densest, plane


def floor_text(floor):
    """로그용 바닥 높이. 가장 촘촘한 층을 바닥으로 쓰지 않았으면 그 높이도 알린다."""
    text = f"floor z {floor[0]:.2f} m"
    if floor[0] != floor[3]:
        text += f" (where the robot started; the densest layer of the map, z {floor[3]:.2f} m, is NOT used)"
    return text


def _tile_key(xy):
    t = np.floor(xy / TILE).astype(np.int64)
    return t[:, 0] * 1_000_003 + t[:, 1]


def _height(p, floor):
    """점마다 바닥 위 높이."""
    _, tiles, tile_z, _, plane = floor
    z0 = p[:, :2] @ plane[:2] + plane[2]
    if len(tiles):
        key = _tile_key(p[:, :2])
        i = np.clip(np.searchsorted(tiles, key), 0, len(tiles) - 1)
        hit = tiles[i] == key
        z0[hit] = tile_z[i[hit]]
    return p[:, 2] - z0


def classify(p, floor):
    """점마다 (장애물 여부, 바닥 여부)."""
    h = _height(p, floor)
    return (h > BAND[0]) & (h < BAND[1]), np.abs(h) <= FLOOR_TOL


def drop_self(p, origin):
    """로봇 자신의 점(origin인 LiDAR에서 MIN_RANGE 안)을 뺀 점. 둘은 같은 좌표계여야 한다."""
    return p[np.linalg.norm(p - origin, axis=1) > MIN_RANGE]


def false_near(depth):
    """햇빛이나 밝은 창이 만든 가짜 뎁스 화소: 가까운데 이웃과 이어진 무리가 작다. depth는 뎁스 영상(m), 값 없음은 NaN.

    0.3 m 더 먼 화소까지 이어 본다(NEAR_DEPTH를 지나는 벽의 앞 끝이 작은 무리로 잘리지 않게). 뎁스 차이는 보지 않는다: 애매하면 무리가 커져 남는다.
    shortcut: 렌즈에서 z m 앞에 보이는 넓이가 20 (z/96.7)^2 m²(0.7 m에서 3.2 cm 각)보다 작은 물건도 버린다, 그런 것을 피해야 하면 여러 장을 본다"""
    group, _ = label(depth < NEAR_DEPTH + 0.3)
    return (depth < NEAR_DEPTH) & (np.bincount(group.ravel())[group] < MIN_BLOB)


def to_grid(p, floor):
    """(int8 격자 [행=y, 열=x], 왼쪽 아래 원점 xy). 100 장애물, 0 빈 공간, -1 미확인."""
    obstacle, ground = classify(p, floor)
    used = p[obstacle | ground]
    # 유리 너머 반사로 생긴 먼 이상점이 지도 크기를 키우지 않게 한다 (map_viewer와 같은 기준)
    lo = np.percentile(used[:, :2], 0.5, axis=0) - 1.0
    hi = np.percentile(used[:, :2], 99.5, axis=0) + 1.0
    shape = tuple(np.ceil((hi - lo) / RES).astype(int)[::-1] + 1)
    grid = np.full(shape, -1, dtype=np.int8)
    for mask, value in ((ground, 0), (obstacle, 100)):  # 장애물을 나중에 써서 바닥을 덮는다
        cell = _flat_cell(p[mask, :2], lo, shape)
        grid.ravel()[cell[cell >= 0]] = value
    # 무대 끝 너머로 보이는 아래층 바닥은 장애물이다. 미확인으로 두면 계획기가 지나갈 수 있다(allow_unknown)
    low, near_low = _lower_ground(p, floor, lo, shape)
    grid[low] = 100
    occupied = grid == 100
    # 받쳐 주는 점이 없는 장애물 칸(반사 잡음, 바닥 잡음)은 지운다. 실제 장애물은 실시간 스캔 층이 다시 찍는다
    grid[_stray(p, floor, lo, occupied)] = 0
    # 지도 점 간격(0.2 m)이 칸보다 넓어 바닥에 구멍이 난다: 바닥 칸 옆의 미확인 칸은 빈 공간으로 메운다
    _fill_floor_holes(grid)
    # 무대 끝 바로 뒤는 아래층 바닥이 LiDAR에 가려(0.6 m 무대, 0.4 m 높이 LiDAR면 끝까지 거리의 1.5배) 미확인으로 남고,
    # 미확인 칸은 실시간 장애물 층의 광선이 빈 공간으로 바꾼다. 장애물 칸은 그대로 남으므로 막아 둔다
    grid[(grid == -1) & near_low] = 100
    return grid, lo


def _stray(p, floor, lo, occupied):
    """장애물 칸 중 잡음으로 보고 지울 칸: 점이 적고, 한 높이에만 있고, 작은 무리인 칸. 큰 무리에서는 가시(_spurs)만 지운다."""
    h = _height(p, floor)
    cell = _flat_cell(p[:, :2], lo, occupied.shape)

    def count(low, high):
        inside = (h > low) & (h < high) & (cell >= 0)
        return np.bincount(cell[inside], minlength=occupied.size).reshape(occupied.shape)

    support = convolve(count(BAND[0], SUPPORT_TOP), np.ones((5, 5), int), mode="constant")
    sure = occupied & (support >= MIN_SUPPORT)
    sure &= _count3x3(sure) >= 2
    # 가는 기둥은 점이 서너 개뿐이어도 높이 구간의 아래, 가운데, 위에 모두 있다
    third = np.linspace(*BAND, 4)
    sure |= occupied & np.all([_count3x3(count(*part) > 0) > 0 for part in zip(third[:-1], third[1:])], axis=0)
    # 넓게 붙은 무리는 벽, 낮고 넓은 물건, 아래층 바닥(MIN_DROP_CELLS)이다
    group, _ = label(occupied, np.ones((3, 3)))
    sure |= occupied & (np.bincount(group.ravel()) >= MIN_GROUP)[group]
    # 장애물 점 없이 막힌 칸은 아래층 바닥이므로 가시가 아니다
    weak = sure & (count(*BAND) > 0) & (support < np.minimum(MAX_SPUR_SUPPORT, SPUR_SUPPORT * maximum_filter(support, 11)))
    return occupied & ~sure | _spurs(sure, weak)


def _spurs(occupied, weak):
    """성긴 칸(weak) 중 지울 가시: 촘촘한 물체에서 빈 곳으로 뻗은 가는 조각. 둘을 잇거나 틈을 막는 조각과 넓은 조각은 남긴다.

    shortcut: 촘촘한 곳에서 0.5 m 넘게 뻗은 가시는 끝이 weak가 아니라 통째로 남는다, 그런 가시가 길을 막으면 _stray의 비교 범위(11칸)를 넓힌다"""
    block = np.ones((5, 5), int)
    weak = weak & ~binary_dilation(weak & (convolve(weak.astype(int), block, mode="constant") >= 15), block)  # 벽 옆의 낮고 넓은 물건
    near = np.hypot(*np.mgrid[-SPUR_REACH:SPUR_REACH + 1, -SPUR_REACH:SPUR_REACH + 1]) <= SPUR_REACH
    left = np.pad(occupied, SPUR_REACH, constant_values=True)  # 지도 밖도 물체로 친다
    piece, _ = label(np.pad(weak, SPUR_REACH), np.ones((3, 3)))
    for i, (rows, cols) in enumerate(find_objects(piece), 1):
        window = tuple(slice(s.start - SPUR_REACH, s.stop + SPUR_REACH) for s in (rows, cols))
        mine = piece[window] == i
        rest = left[window] & ~mine
        touching = (rest & binary_dilation(mine, np.ones((3, 3)))).any()
        if touching and label(rest & binary_dilation(mine, near), np.ones((3, 3)))[1] == 1:  # 붙어 있는 그 물체 말고는 가까이에 없다
            left[window] = rest
    return occupied & ~left[SPUR_REACH:-SPUR_REACH, SPUR_REACH:-SPUR_REACH]


def _lower_ground(p, floor, lo, shape):
    """(아래층 바닥 칸, 거기서 DROP_CLOSE 안의 칸). 바닥이나 장애물 점이 있는 칸은 아래층 바닥이 아니다."""
    below = p[_height(p, floor) < -DROP, :2]
    if len(below) < MIN_DROP_POINTS * MIN_DROP_CELLS:
        return np.zeros((2, *shape), dtype=bool)
    obstacle, ground = classify(p, floor)
    count = lambda xy: np.bincount(1 + _flat_cell(xy, lo, shape), minlength=1 + shape[0] * shape[1])[1:].reshape(shape)  # noqa: E731
    group, _ = label((count(below) >= MIN_DROP_POINTS) & (count(p[obstacle | ground, :2]) == 0), np.ones((3, 3)))
    low = (np.bincount(group.ravel()) >= MIN_DROP_CELLS)[group] & (group > 0)
    return low, (distance_transform_edt(~low) * RES <= DROP_CLOSE) & low.any()


def _fill_floor_holes(grid):
    grid[(grid == -1) & (_count3x3(grid == 0) >= 2)] = 0


def _flat_cell(xy, lo, shape):
    """점마다 격자를 한 줄로 폈을 때의 칸 번호. 격자 밖은 -1."""
    cell = np.floor((xy - lo) / RES).astype(int)
    inside = ((cell >= 0) & (cell < shape[::-1])).all(axis=1)
    return np.where(inside, cell[:, 1] * shape[1] + cell[:, 0], -1)


def _count3x3(mask):
    """칸마다 자신을 포함한 3x3 이웃 중 참인 칸의 수."""
    padded = np.pad(mask.astype(np.int16), 1)
    h, w = mask.shape
    return sum(padded[dy:dy + h, dx:dx + w] for dy in range(3) for dx in range(3))


def _voxel_key(p):
    v = np.floor(p / CHANGE_VOXEL).astype(np.int64)
    return (v[:, 0] * (1 << 21) + v[:, 1]) * (1 << 21) + v[:, 2]


class ChangeLayer:
    """고정된 기준 지도 위에 변화를 얹은 격자. 기준 지도는 읽기만 하고, 격자의 크기와 원점은 늘 기준 격자와 같다."""

    def __init__(self, p, floor):
        self.floor = floor
        self.reference, self.lo = to_grid(p, floor)
        shape = self.reference.shape
        obstacle, ground = classify(p, floor)
        cell = _flat_cell(p[:, :2], self.lo, shape)
        kept = self.reference.ravel()[cell] == 100
        self.free = np.zeros(shape, dtype=bool)  # 물건이 없으면 빈 공간인 칸: 바닥이 보였거나 잡음으로 보고 지운 칸
        self.free.ravel()[cell[(cell >= 0) & (ground | (obstacle & ~kept))]] = True
        used = obstacle & kept & (cell >= 0)
        # 0.15~0.20 m 점은 감지가 판단하지 못한다: 같은 칸에 더 높은 점이 있으면 그 점만 보고, 없으면 자기 복셀을 따른다
        judged = used & (_height(p, floor) > CHANGE_FLOOR)
        has_judged = np.zeros(shape, dtype=bool)
        has_judged.ravel()[cell[judged]] = True
        used = judged | (used & ~has_judged.ravel()[cell])
        # 같은 칸, 같은 복셀의 점은 하나면 된다
        self.key, self.cell = np.unique(np.c_[_voxel_key(p[used]), cell[used]], axis=0).T
        _, self.near_low = _lower_ground(p, floor, self.lo, shape)
        self.drop = self.reference == 100  # 장애물 점 없이 막힌 칸은 아래층 바닥과 그 둘레다. 치워질 물건이 아니므로 늘 막아 둔다
        self.drop.ravel()[self.cell] = False

    def apply(self, removed, added):
        """기준 지도 - removed 복셀 안의 장애물 점 + added 복셀. 둘 다 복셀 중심 (n, 3)."""
        shape = self.reference.shape
        # self.cell의 점이 하나라도 남은 칸은 장애물이다. 이웃이 치워져 홀로 남아도 지우지 않는다(가는 다리일 수 있다)
        occupied = self.drop.copy()
        occupied.ravel()[self.cell[~np.isin(self.key, _voxel_key(removed))]] = True
        # 치운 자리도 바닥이 보였던 칸과 그 옆 칸만 빈 공간이 되고, 나머지는 미확인이다
        grid = np.where(occupied, 100, np.where(self.free, 0, -1)).astype(np.int8)
        _fill_floor_holes(grid)
        grid[(grid == -1) & self.near_low] = 100  # to_grid와 같다: 물건을 치운 자리가 무대 끝을 열지 않게 한다
        in_band, _ = classify(added, self.floor)
        # 복셀이 걸치는 칸을 모두 칠한다. 세 점의 간격이 칸보다 좁아 빠지는 칸이 없다
        side = np.array([-1, 0, 1]) * (CHANGE_VOXEL / 2 - 0.001)
        spread = np.array([(dx, dy) for dx in side for dy in side])
        cell = _flat_cell((added[in_band, None, :2] + spread).reshape(-1, 2), self.lo, shape)
        grid.ravel()[cell[cell >= 0]] = 100
        return grid


def read_ply(path):
    raw = open(path, "rb").read()
    h = raw.index(b"end_header\n") + len(b"end_header\n")
    return np.frombuffer(raw[h:], dtype="<f4").reshape(-1, 3).astype(float)


def self_test():
    rng = np.random.default_rng(0)
    xy = rng.uniform([-10, -5], [10, 5], (60000, 2))
    tilt = 0.012 * xy[:, 0]  # 10 m에서 12 cm 기운 바닥
    ground = np.c_[xy, tilt + rng.normal(0, 0.01, len(xy))]
    wall_y = rng.uniform(-5, 5, 4000)
    wall = np.c_[np.full(4000, 9.0), wall_y, 0.012 * 9 + rng.uniform(0, 2.0, 4000)]
    ceiling = np.c_[rng.uniform([-10, -5], [10, 5], (5000, 2)), np.full(5000, 2.5)]
    p = np.r_[ground, wall, ceiling]
    floor = fit_floor(p)
    grid, lo = to_grid(p, floor)
    col = lambda x: int((x - lo[0]) / RES)  # noqa: E731
    row = lambda y: int((y - lo[1]) / RES)  # noqa: E731
    assert (grid[row(-4):row(4), col(9.0)] == 100).mean() > 0.9, "wall must be occupied"
    for x in (-9.0, 0.0, 8.0):  # 기운 바닥의 양 끝도 장애물이 아니어야 한다
        patch = grid[row(-4):row(4), col(x) - 2:col(x) + 2]
        assert (patch == 100).mean() < 0.01 and (patch == 0).mean() > 0.5, (x, (patch == 100).mean())
    obstacle, _ = classify(np.array([[0, 0, 0.4], [0, 0, 0.02], [0, 0, 2.5], [-9, 0, -0.108]]), floor)
    assert obstacle.tolist() == [True, False, False, False], obstacle
    lidar = np.array([5.0, -3.0, 0.4])
    around = lidar + [[0.3, 0, 0], [0, -0.5, 0], [0, 0, 0.5], [0.7, 0, 0], [0, 0.5, -0.5]]
    assert np.array_equal(drop_self(around, lidar), around[3:]), "only the robot's own points go"
    depth = np.full((120, 160), np.nan)
    depth[100:] = 1.0  # 바닥
    depth[:60, 100:] = 3.0  # 먼 벽
    depth[5:100, 40:44] = 0.7  # 3 cm 기둥
    depth[70:75, 60:64] = 0.7  # 딱 MIN_BLOB
    depth[30:33, 80:86] = depth[20:23, 110:116] = 0.4  # 가짜 18화소: 값 없는 곳과 먼 벽 앞
    depth[80, 80] = NEAR_DEPTH + 0.1  # 멀면 한 화소라도 남는다
    depth[65:70, 100:110] = np.linspace(NEAR_DEPTH - 0.02, NEAR_DEPTH + 0.2, 10)  # 비스듬한 벽의 가까운 끝 5화소
    assert np.array_equal(false_near(depth), depth == 0.4), "only small near blobs go"
    lone = np.zeros((5, 5), bool)
    lone[2, 2] = lone[0, 0] = lone[0, 1] = True
    assert _count3x3(lone)[2, 2] == 1 and _count3x3(lone)[0, 0] == 2
    for rate in (5.3, 6, 8, 9, 10, 12, 15):  # 입력 10초, 지터 ±5 ms
        n = int(rate * 10)
        next_due, done = -np.inf, []
        for i, now in enumerate(np.arange(n) / rate + rng.uniform(-0.005, 0.005, n)):
            following = due(next_due, now)
            if following is not None:
                next_due = following
                done.append(i)
        hz = len(done) / 10
        assert done[0] == 0 and abs(hz - min(rate, 5)) <= 0.3 and hz <= 5.5, (rate, hz)
        assert rate not in (10, 15) or abs(len(done) - 50) <= 1, (rate, len(done))
        print(f"{rate} Hz input: {len(done)} of {n} processed in 10 s")
    stray_self_test()
    spur_self_test()
    slope_self_test()
    stage_self_test()
    change_self_test(rng)
    print("self-test ok")


def stray_self_test():
    """바닥 위의 가는 기둥과 낮고 넓은 물건은 남고, 떨어진 잡음 점은 지워진다."""
    rng = np.random.default_rng(3)
    ground = np.c_[rng.uniform(-5, 5, (100000, 2)), -0.41 + rng.normal(0, 0.01, 100000)]
    post = np.array([[2.05, 2.05, z - 0.41] for z in (0.1, 0.3, 0.5, 0.7, 0.9)])  # 복셀 한 줄, 높이 0.9 m
    pair = np.array([[-2.05, 2.05, -0.16], [-1.95, 2.05, -0.16]])
    pallet = np.array([[x, y, -0.2] for x in np.arange(-0.45, 0.5, 0.1) for y in np.arange(-3.45, -2.5, 0.1)])  # 1x1 m, 높이 한 층
    rail = np.array([[3.05, y, z] for y in np.arange(-2, 2, 0.1) for z in (0.44, 0.47)])  # 유리벽 가로대: 높이 0.85, 0.88 m
    dips = np.array([[3.05, y, 0.34] for y in np.arange(-1.8, 1.8, 0.4)] + [[3.05, y, 0.34] for y in np.arange(-1.7, 1.8, 0.4)])
    p = np.r_[ground, post, pair, pallet, rail, dips]
    floor = fit_floor(p)
    layer = ChangeLayer(p, floor)
    grid, lo = to_grid(p, floor)
    at = lambda q: grid.ravel()[_flat_cell(q[:, :2], lo, grid.shape)]  # noqa: E731
    assert (at(post) == 100).all(), "a thin post must stay"
    assert (at(pair) == 0).all(), "two stray points must go"
    assert (at(pallet) == 100).all(), "a low wide object must stay"
    assert (at(dips) == 100).all(), "a rail just above the band must keep its few points in the band"
    assert np.array_equal(layer.apply(np.empty((0, 3)), np.empty((0, 3))), grid)


def spur_self_test():
    """기둥에서 빈 곳으로 0.5 m 뻗은 성긴 가시는 지워지고, 똑같이 성겨도 두 기둥을 잇는 줄, 벽 앞의 가로대와 낮고 넓은 물건은 남는다."""
    rng = np.random.default_rng(4)
    ground = np.c_[rng.uniform(-5, 5, (100000, 2)), -0.41 + rng.normal(0, 0.01, 100000)]
    pillars = [np.c_[rng.uniform(-0.3, 0.3, (800, 2)) + at, rng.uniform(-0.41, 2, 800)] for at in ((-3, 3), (-3, -3), (0, -3))]
    line = lambda x, y: np.array([[a, y + 0.05, z] for a in x for z in (-0.1, 0.2)])  # noqa: E731
    spur, row = line(np.arange(-2.65, -2.2, 0.1), 3), line(np.arange(-2.65, -0.3, 0.1), -3)
    wall = np.c_[rng.uniform(4.0, 4.1, 8000), rng.uniform(-4, 4, 8000), rng.uniform(-0.41, 2, 8000)]
    rail = np.array([[3.55, y, z] for y in np.arange(-3.95, 0, 0.1) for z in (0.3, 0.44)])  # 벽 0.4 m 앞
    pallet = np.array([[x, y, -0.2] for x in np.arange(3.55, 4, 0.1) for y in np.arange(1.05, 2, 0.1)])  # 벽에 붙은 0.5x1 m, 높이 한 층
    p = np.concatenate([ground, *pillars, spur, row, wall, rail, pallet])
    floor = fit_floor(p)
    grid, lo = to_grid(p, floor)
    at = lambda q: grid.ravel()[_flat_cell(q[:, :2], lo, grid.shape)]  # noqa: E731
    assert (at(spur)[4:] == 0).all(), "a sparse spur on a pillar must go"
    for thing, name in ((row, "a sparse row between two pillars"), (rail, "a rail in front of a wall"), (pallet, "a low wide object at a wall")):
        assert (at(thing) == 100).all(), name + " must stay"
    assert np.array_equal(ChangeLayer(p, floor).apply(np.empty((0, 3)), np.empty((0, 3))), grid)


def slope_self_test():
    """출발점에서 60 m까지 1.5%로 올라가는 바닥(끝은 +0.9 m)과 그 끝의 벽 (2026-12-29 실제 지도)."""
    rng = np.random.default_rng(2)
    xy = rng.uniform([-3, -5], [60, 5], (200000, 2))
    ground = np.c_[xy, -0.41 + 0.015 * xy[:, 0] + rng.normal(0, 0.01, len(xy))]
    wall = np.c_[rng.uniform(59.0, 59.05, 4000), rng.uniform(-5, 5, 4000), -0.41 + 0.015 * 59 + rng.uniform(0, 2, 4000)]
    p = np.r_[ground, wall]
    grid, lo = to_grid(p, fit_floor(p))
    rows = slice(int((-4 - lo[1]) / RES), int((4 - lo[1]) / RES))
    col = lambda x: int((x - lo[0]) / RES)  # noqa: E731
    far = grid[rows, col(50):col(58)]
    assert (far == 0).mean() > 0.99 and not (far == 100).any(), ((far == 0).mean(), (far == 100).mean())
    assert (grid[rows, col(59.02)] == 100).mean() > 0.9, "the wall at the far end must be occupied"


def stage_self_test():
    """8x4 m 무대에서 출발해 0.6 m 아래의 20x26 m 홀까지 본 지도. 무대 끝에서 1 m는 가려서 보이지 않는다."""
    rng = np.random.default_rng(1)

    def level(half, z, n):
        return np.c_[rng.uniform([-half[0], -half[1]], half, (n, 2)), z + rng.normal(0, 0.003, n)]

    def beyond(xy, half):
        return (np.abs(xy) > half).any(axis=1)

    def at_tables(xy, margin=0.0):
        return ((np.abs(np.abs(xy) - (7.0, 7.5)) < np.array([1.5, 3.0]) + margin)).all(axis=1)

    # 홀 바닥은 실제 지도처럼 칸마다 점이 2개쯤이라 3개 이상인 칸은 셋 중 하나다
    stage, hall = level((4, 2), -0.41, 50000), level((10, 13), -1.01, 110000)
    hall = hall[beyond(hall[:, :2], (5, 3)) & ~at_tables(hall[:, :2])]
    tables = level((8.5, 10.5), -0.27, 600000)  # 탁자 상판: 무대보다 0.14 m 높고, 모두 합치면 무대보다 점이 많다
    tables = tables[at_tables(tables[:, :2])][:60000]
    walls = np.concatenate([np.c_[np.full(5000, x), rng.uniform(-13, 13, 5000), rng.uniform(-1.0, 2.0, 5000)]
                            for x in (-10.0, 10.0)]
                           + [np.c_[rng.uniform(-10, 10, 5000), np.full(5000, y), rng.uniform(-1.0, 2.0, 5000)]
                              for y in (-13.0, 13.0)])
    rail = rng.uniform([4.4, -0.5, -0.1], [4.6, 0.5, 0.3], (2000, 3))  # 가려진 띠 위에 보이는 물건
    p = np.concatenate([stage, hall, tables, walls, rail])
    assert len(tables) > len(stage)
    floor = fit_floor(p)
    assert abs(floor[0] + 0.41) < 0.011 and abs(floor[3] + 1.01) < 0.011 and "NOT used" in floor_text(floor), floor
    grid, lo = to_grid(p, floor)
    y, x = np.indices(grid.shape)
    centers = np.c_[x.ravel(), y.ravel()] * RES + lo + RES / 2
    on_stage = ~beyond(centers, (3.8, 1.8)).reshape(grid.shape)
    strip = (beyond(centers, (4.2, 2.2)) & ~beyond(centers, (4.9, 2.9))).reshape(grid.shape)
    in_hall = (beyond(centers, (5.2, 3.2)) & ~beyond(centers, (9.8, 12.8)) & ~at_tables(centers, 0.3)).reshape(grid.shape)
    share = lambda area, value: (grid[area] == value).mean()  # noqa: E731
    print(f"stage: {floor_text(floor)}; stage free {share(on_stage, 0):.0%}, occupied {share(on_stage, 100):.0%}; "
          f"hidden strip occupied {share(strip, 100):.0%}; hall floor occupied {share(in_hall, 100):.0%}")
    assert share(on_stage, 0) == 1 and share(strip, 100) == 1 and share(in_hall, 100) > 0.99
    obstacle, _ = classify(np.array([[0, 0, -0.41], [0, 0, 0.0]]), floor)
    assert obstacle.tolist() == [False, True], "live points: the stage floor is no obstacle, a box on it is"
    none = np.empty((0, 3))
    layer = ChangeLayer(p, floor)
    assert np.array_equal(layer.apply(none, none), grid), "blocked cells stay blocked in the change layer"
    gone = layer.apply(np.floor(np.concatenate([hall, rail]) / CHANGE_VOXEL) * CHANGE_VOXEL + 0.1, none)
    assert (gone[strip] == 100).all(), "the place of a removed object in the strip must not open it"

    # 무대보다 8 cm 높은 상판이 한쪽에만 있는 100 m 홀: 평면이 기울어 먼 홀 바닥을 바닥으로 삼으면 안 된다
    hall = level((50, 50), -1.01, 1_000_000)
    side = rng.uniform([6, -8, -0.335], [12, 8, -0.325], (60000, 3))
    wide = np.concatenate([stage, hall[beyond(hall[:, :2], (5, 3))], side])
    assert (_height(hall, fit_floor(wide)) < -DROP).all(), "the hall floor must stay lower ground"

    many = np.resize(p, (1_200_000, 3))
    start = time.perf_counter()
    to_grid(many, floor)
    print(f"to_grid, {len(many)} points with lower ground: {time.perf_counter() - start:.2f} s")

    flat = np.concatenate([level((10, 13), -0.41, 500000), walls])
    flat = flat[(np.abs(flat[:, :2] - 6) > 1).any(axis=1)]  # 바닥이 보이지 않는 2x2 m
    floor = fit_floor(flat)
    assert floor[0] == floor[3] and abs(floor[0] + 0.41) < 0.011 and "NOT used" not in floor_text(floor), floor
    before, lo = to_grid(flat, floor)
    corner = np.floor((np.array([6, 6]) - lo) / RES)
    for side, same in ((3, True), (4, False)):  # 붙어 있는 낮은 칸 9개는 반사 잡음, 16개는 아래층 바닥
        cells = np.indices((side, side)).reshape(2, -1).T + corner
        low = np.repeat(np.c_[(cells + 0.5) * RES + lo, np.full(len(cells), -1.2)], MIN_DROP_POINTS, axis=0)
        after, _ = to_grid(np.concatenate([flat, low]), floor)
        changed = after != before
        assert (not changed.any() if same else changed.any()), side
        assert (before[changed] == -1).all() and (after[changed] == 100).all(), "only unknown cells are closed"

    tilted = level((10, 13), -0.41, 200000)  # 출발한 곳의 바닥만 2 cm 낮다 (2026-12-26 실제 지도)
    tilted[np.hypot(tilted[:, 0], tilted[:, 1]) <= START_RADIUS, 2] -= 0.02
    assert np.allclose(base_floor(tilted), -0.41, atol=0.001), base_floor(tilted)
    thin = np.concatenate([stage[:MIN_FLOOR_POINTS - 1], hall])  # 출발 높이에 바닥이라 할 층이 없다
    base, densest = base_floor(thin)
    assert base == densest and abs(base + 1.01) < 0.011, (base, densest)


def change_self_test(rng):
    detector = runpy.run_path(str(Path(__file__).with_name("map_change_node.py")))
    assert (CHANGE_VOXEL, CHANGE_FLOOR, MIN_RANGE) == (detector["VOXEL"], detector["FLOOR_H"], detector["MIN_RANGE"])
    z0 = -0.41
    box_a, box_b = ((-3.5, -1.5), (-2.5, -0.5)), ((2.5, 1.5), (3.5, 2.5))  # 1 m 상자, 높이 0.9 m

    def inside(xy, box, margin=0.0):
        return ((xy > np.array(box[0]) - margin) & (xy < np.array(box[1]) + margin)).all(axis=1)

    def solid(box, n, height, bottom=0.1):
        return rng.uniform([*box[0], z0 + bottom], [*box[1], z0 + height], (n, 3))

    ground = np.c_[rng.uniform([-8, -5], [8, 5], (100000, 2)), z0 + rng.normal(0, 0.01, 100000)]
    ground = ground[~inside(ground, (box_a[0] + (-9,), box_a[1] + (9,)))
                    & ~inside(ground, (box_b[0] + (-9,), box_b[1] + (9,)))]  # 상자 밑의 바닥은 본 적이 없다
    walls = np.concatenate([solid(((x, -5.0), (x + 0.05, 5.0)), 8000, 2.0) for x in (-8.0, 8.0)])
    in_a, in_b = solid(box_a, 4000, 0.9), solid(box_b, 4000, 0.9)
    box_g, box_h = ((-3.5, 1.5), (-2.5, 2.5)), ((3.6, 1.5), (4.6, 2.5))  # h: 상자 B 바로 옆의 낮은 턱
    g_low, g_high = solid(box_g, 1000, 0.185, 0.16), solid(box_g, 4000, 0.9, 0.22)
    sill = solid(box_h, 1000, 0.18, 0.16)
    box_i, box_rim = ((-0.5, -3.5), (0.5, -2.5)), ((-0.6, -3.5), (-0.5, -2.5))  # 테두리는 상자와 같은 복셀, 다른 칸
    in_i = np.concatenate([solid(box_i, 2000, 0.208, 0.205), solid(box_i, 4000, 0.9, 0.22)])
    rim = solid(box_rim, 1000, 0.19, 0.16)
    p = np.concatenate([ground, walls, in_a, in_b, g_low, g_high, sill, in_i, rim])
    before, floor, none = p.copy(), fit_floor(p), np.empty((0, 3))
    layer = ChangeLayer(p, floor)
    reference, lo = to_grid(p, floor)
    y, x = np.indices(reference.shape)
    centers = np.c_[x.ravel(), y.ravel()] * RES + lo + RES / 2

    def area(box, margin):
        return inside(centers, box, margin).reshape(reference.shape)

    def voxels(q):
        return (np.unique(np.floor(q / CHANGE_VOXEL), axis=0) + 0.5) * CHANGE_VOXEL

    same = layer.apply(none, none)  # (a)
    assert np.array_equal(same, reference) and np.array_equal(layer.lo, lo) and same.dtype == reference.dtype
    assert (reference[area(box_a, -0.1)] == 100).all() and (reference[area(box_b, -0.1)] == 100).all()

    gone = layer.apply(voxels(in_a), none)  # (b)
    around = area(box_a, 0.2)
    assert gone.shape == reference.shape and np.array_equal(gone[~around], reference[~around])
    assert not (gone[around] == 100).any()
    assert (gone[area(box_a, -0.2)] == -1).all(), "a floor that was never seen must stay unknown"

    top = voxels(in_a[in_a[:, 2] > 0.0])  # (c) 바닥 위 0.41 m보다 높은 곳만 치움
    assert (layer.apply(top, none)[area(box_a, -0.1)] == 100).all()

    box_c = np.array([[x, y, z] for x in (-0.3, -0.1) for y in (0.1, 0.3) for z in (-0.3, -0.1)])  # (d)
    new = layer.apply(none, box_c)
    around = area(((-0.4, 0.0), (0.0, 0.4)), 0.1)
    assert (new[area(((-0.4, 0.0), (0.0, 0.4)), 0.0)] == 100).all() and np.array_equal(new[~around], same[~around])
    assert (layer.apply(none, box_c[-1:]) == 100).sum() >= (same == 100).sum() + 4, "one voxel must not vanish"
    assert np.array_equal(layer.apply(none, np.array([[-0.3, 0.1, 3.0], [500.0, 0.1, -0.1]])), same)

    assert not np.isin(_voxel_key(g_low), _voxel_key(g_high)).any()  # (g) 낮은 점의 복셀은 없어졌다고 알려지지 않는다
    around = area(box_g, 0.2)
    assert (reference[area(box_g, -0.1)] == 100).all() and not (layer.apply(voxels(g_high), none)[around] == 100).any()
    without_b = layer.apply(voxels(in_b), none)  # (h) 옆 물건만 치우면 낮은 턱은 남는다
    assert (without_b[area(box_h, 0.0)] == 100).all() and not (without_b[area(box_b, -0.1)] == 100).any()

    cell_i, cell_rim = (_flat_cell(q[:, :2], lo, reference.shape) for q in (in_i, rim))  # (i)
    rim_only = np.setdiff1d(cell_rim, cell_i)
    assert len(rim_only) >= 5 and (reference.ravel()[rim_only] == 100).all()
    assert not (layer.apply(voxels(in_i), none)[area(box_i, 0.3)] == 100).any(), "the rim goes with its box"

    assert np.array_equal(layer.apply(none, none), reference) and np.array_equal(p, before)  # (e)

    big = np.concatenate([np.c_[rng.uniform([-20, -15], [20, 15], (800000, 2)), z0 + rng.normal(0, 0.01, 800000)],
                          *(solid((c, c + 1.0), 10000, 1.0) for c in rng.uniform([-19, -14], [18, 13], (40, 2)))])
    floor = fit_floor(big)  # (f)
    start = time.perf_counter()
    layer = ChangeLayer(big, floor)
    print(f"change layer: {len(big)} map points, set up once in {time.perf_counter() - start:.2f} s")
    removed = rng.permutation(voxels(big[classify(big, floor)[0]]))[:300]
    added = np.floor(rng.uniform([-19, -14, z0 + 0.3], [19, 14, 0.2], (50, 3)) / 0.2) * 0.2 + 0.1
    took = []
    for _ in range(5):
        start = time.perf_counter()
        layer.apply(removed, added)
        took.append((time.perf_counter() - start) * 1000)
    print(f"one update, {layer.reference.shape[1]}x{layer.reference.shape[0]} cells, {len(removed)} removed and "
          f"{len(added)} added voxels: median {np.median(took):.0f} ms, max {max(took):.0f} ms")


def run_node():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from tf2_ros import Buffer, TransformException, TransformListener
    from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    xyz = lambda msg: point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")).astype(float)  # noqa: E731

    class GridMap(Node):
        def __init__(self):
            super().__init__("grid_map")
            self.floor = None  # 전역 지도에서 잡은 바닥. 없으면 스캔마다 새로 잡는다
            self.scan_floor = None  # 마지막 스캔에 쓴 바닥. 뎁스 점은 좁은 앞쪽만 보여 바닥을 스스로 잡지 않는다
            self.scans = 0
            self.scan_due = self.depth_due = -np.inf  # 다음에 처리할 예정 시각 (time.monotonic)
            self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
            self.obstacle_pub = self.create_publisher(PointCloud2, "/nav/obstacle_points", 5)
            self.depth_pub = self.create_publisher(PointCloud2, "/nav/depth_obstacle_points", 5)
            self.tf = Buffer()
            self.tf_listener = TransformListener(self.tf, self)
            self.create_subscription(PointCloud2, "/map_3d", self.on_map, latched)
            self.create_subscription(PointCloud2, "/initial_map", self.on_saved_map, latched)
            self.create_subscription(PointCloud2, "/glim_ros/aligned_points_corrected", self.on_scan,
                                     qos_profile_sensor_data)
            self.create_subscription(PointCloud2, "/nav/depth/points", self.on_depth, qos_profile_sensor_data)
            self.apply_changes = self.declare_parameter("apply_map_changes", False).value
            self.layer = None  # 저장 지도와 변화를 합친 격자 (ChangeLayer)
            if self.apply_changes:
                self.changes = {"removed": np.empty((0, 3)), "added": np.empty((0, 3))}
                self.changed = False  # 아직 /map에 반영하지 않은 메시지가 있다
                for name in self.changes:
                    self.create_subscription(PointCloud2, f"/quad_map_changes/{name}",
                                             lambda msg, name=name: self.on_change(name, msg), latched)
                self.change_timer = self.create_timer(CHANGE_PERIOD, self.update_map)

        def on_map(self, msg):
            p = xyz(msg)
            p = p[np.isfinite(p).all(axis=1)]
            if len(p) >= 1000:
                self.floor = fit_floor(p)
                self.layer = None
                self.publish_map(*to_grid(p, self.floor), self.floor, msg.header, "global map")

        def on_saved_map(self, msg):
            if not self.apply_changes:
                self.on_map(msg)
                return
            p = xyz(msg)
            p = p[np.isfinite(p).all(axis=1)]
            if len(p) < 1000:
                return
            if self.layer is not None:  # 지도가 새로 오면 옛 지도에 대한 변화는 버린다
                self.changes = {name: np.empty((0, 3)) for name in self.changes}
            self.floor = fit_floor(p)
            self.layer = ChangeLayer(p, self.floor)
            self.map_header, self.last_grid = msg.header, None
            self.changed = True
            self.update_map()  # 지도보다 먼저 온 변화도 여기서 반영된다
            self.change_timer.reset()

        def on_change(self, name, msg):
            p = xyz(msg)
            self.changes[name] = p[np.isfinite(p).all(axis=1)]
            self.changed = True

        def update_map(self):
            """변화를 반영한 격자가 마지막으로 낸 것과 다를 때만 /map을 낸다. 변화 토픽이 끊기면 마지막 상태로 둔다."""
            if self.layer is None or not self.changed:
                return
            self.changed = False
            grid = self.layer.apply(self.changes["removed"], self.changes["added"])
            if self.last_grid is not None and np.array_equal(grid, self.last_grid):
                return
            before = (self.layer.reference if self.last_grid is None else self.last_grid) == 100
            self.last_grid = grid
            self.map_header.stamp = self.get_clock().now().to_msg()
            self.publish_map(grid, self.layer.lo, self.floor, self.map_header,
                             f"saved map with changes ({(before & (grid != 100)).sum()} cells no longer occupied, "
                             f"{(~before & (grid == 100)).sum()} newly occupied)")

        def in_map(self, msg, keep=True):
            """(map 좌표 헤더, keep인 유한한 점). 바닥 높이는 map 좌표로 잡혀 있다. 위치를 아직 못 찾았으면 (None, None)."""
            if msg.header.frame_id != "map":
                try:
                    msg = do_transform_cloud(
                        msg, self.tf.lookup_transform("map", msg.header.frame_id, rclpy.time.Time()))
                except TransformException:
                    return None, None
            p = xyz(msg)
            return msg.header, p[np.isfinite(p).all(axis=1) & keep]

        def on_scan(self, msg):
            next_due = due(self.scan_due, time.monotonic())
            if next_due is None:
                return
            self.scan_due = next_due
            # GLIM은 map이라고 표시하지만 점은 odom 좌표다. 루프 닫힘 보정은 TF(map→odom)에만 있다
            msg.header.frame_id = "odom"
            header, p = self.in_map(msg)
            if p is None or len(p) < 100:
                return
            floor = self.floor
            if floor is None:
                # GLIM은 로봇이 움직여 첫 서브맵이 생긴 뒤에야 전역 지도를 낸다. 그 전에는 현재 스캔으로
                # 바닥과 지도를 잡아, 서 있는 상태에서도 Nav2가 계획을 세울 수 있게 한다 (2초마다 갱신).
                floor = fit_floor(p)
                if self.scans % 10 == 0:
                    self.publish_map(*to_grid(p, floor), floor, header, "current scan only")
                self.scans += 1
            self.scan_floor = floor
            try:
                # shortcut: 최신 TF라 스캔보다 조금 늦다(map_change_node.py와 같다), 더 빨리 걸으면 스캔 시각으로 조회
                o = self.tf.lookup_transform("map", "livox_frame", rclpy.time.Time()).transform.translation
                p = drop_self(p, np.array([o.x, o.y, o.z]))
            except TransformException as e:  # 스캔을 버리면 Nav2가 장애물을 못 보므로 거르지 않고 낸다
                self.get_logger().warning(f"no LiDAR pose, the robot's own legs stay in /nav/obstacle_points: {e}",
                                          throttle_duration_sec=30.0)
            obstacle, _ = classify(p, floor)
            self.obstacle_pub.publish(point_cloud2.create_cloud_xyz32(header, p[obstacle].astype(np.float32)))

        def on_depth(self, msg):
            next_due = due(self.depth_due, time.monotonic())
            if next_due is None:
                return
            self.depth_due = next_due
            keep = True
            if msg.height > 1:  # 영상 모양이 아닌 점 구름은 이웃을 알 수 없으므로 거르지 않는다
                keep = ~false_near(xyz(msg)[:, 2].reshape(msg.height, msg.width)).ravel()
            header, p = self.in_map(msg, keep)
            if p is None or self.scan_floor is None:
                return
            obstacle, _ = classify(p, self.scan_floor)
            self.depth_pub.publish(point_cloud2.create_cloud_xyz32(header, p[obstacle].astype(np.float32)))

        def publish_map(self, grid, lo, floor, header, source):
            out = OccupancyGrid()
            out.header = header
            out.info.resolution = RES
            out.info.height, out.info.width = grid.shape
            out.info.origin.position.x, out.info.origin.position.y = float(lo[0]), float(lo[1])
            out.info.origin.position.z = float(floor[0])
            out.info.origin.orientation.w = 1.0
            out.data = grid.ravel().tolist()
            self.map_pub.publish(out)
            self.get_logger().info(
                f"/map from {source}: {grid.shape[1]}x{grid.shape[0]} cells, {floor_text(floor)}, "
                f"occupied {(grid == 100).sum()}, free {(grid == 0).sum()}")

    rclpy.init()
    try:
        rclpy.spin(GridMap())
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C 또는 launch의 종료 신호
        pass


def main():
    if "--self-test" in sys.argv:
        self_test()
    elif len(sys.argv) == 4 and sys.argv[1] == "--ply":
        from PIL import Image
        p = read_ply(sys.argv[2])
        floor = fit_floor(p)
        grid, lo = to_grid(p, floor)
        gray = np.select([grid == 100, grid == 0], [0, 255], 128).astype(np.uint8)
        Image.fromarray(np.flipud(gray)).resize((grid.shape[1] * 4, grid.shape[0] * 4), Image.NEAREST).save(sys.argv[3])
        print(f"{sys.argv[3]}: {grid.shape[1]}x{grid.shape[0]} cells at {RES} m, origin {lo.round(2)}, "
              f"{floor_text(floor)} ({len(floor[1])} tiles), occupied {(grid == 100).sum()}, free {(grid == 0).sum()}")
    else:
        run_node()


if __name__ == "__main__":
    main()
