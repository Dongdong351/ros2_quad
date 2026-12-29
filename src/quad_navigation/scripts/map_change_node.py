#!/usr/bin/env python3
"""저장 지도와 지금 스캔을 비교해, 없어진 것과 새로 생긴 것을 찾아 알리기만 한다 (변경 층 1단계).

  /initial_map (저장 지도, 고정) + /glim_ros/aligned_points_corrected (현재 스캔)
    → /quad_map_changes/removed (지도에 있는데 레이저가 여러 번 뚫고 지나간 칸)
    → /quad_map_changes/added   (지도에 없는데 한자리에 오래 있는 칸)

위치 추정기가 /alignment_status로 위치가 맞다고 한 동안의 스캔만 쓴다. 틀린 위치로는 변경을 만들지 않는다.
이 노드는 저장 지도, 위치 추정, Nav2를 바꾸지 않는다(apply_map_changes:=true면 grid_map_node.py가 /map에 반영한다). 지도 작성 모드에는 /initial_map이 없어 아무것도 하지 않는다.
바닥은 양쪽 모두에서 뺀다: 바닥은 치워지지 않고, 바닥 점을 가까운 물체로 치면 치운 물건의 아랫부분이 남는다.

  map_change_node.py              ROS 노드로 실행
  map_change_node.py --self-test
"""
import sys
import time

import numpy as np
from scipy.ndimage import maximum_filter, minimum_filter
from scipy.spatial import cKDTree

VOXEL = 0.2            # m, 한 칸. 저장 지도의 점 간격과 같다
MIN_RANGE = 0.6        # m, 이보다 가까운 점은 로봇 자신의 몸과 다리
MAX_RANGE = 12.0       # m, 더 멀면 2도 방향 칸이 0.4 m를 넘고 자세 오차도 커진다
FLOOR_H = 0.2          # m, 바닥 위 이 높이까지는 바닥으로 본다. 장애물 기준(0.15)보다 한 칸 높이로 넉넉히 잡는다
MATCH_DIST = 0.5       # m, 지도 점이 이 안에 있으면 지도에 있던 것. 위치 추정기의 inlier 기준과 같다
ADD_HITS = 10          # 새 물건: 서로 다른 갱신에서 맞은 횟수
ADD_SPAN = 60.0        # s, 처음 맞은 때부터 이만큼 지나야 새 물건. 지나가거나 잠깐 선 사람을 뺀다
STALE = 120.0          # s, 이 동안 안 맞은 후보는 버린다. 드문 잡음이 몇 시간에 걸쳐 쌓이지 않게 한다
BIN_DEG = 2.0          # 도, 방향 칸. 7000점 스캔에서 칸마다 한두 점이 들어온다
MARGIN = 0.3           # m, 이만큼 더 멀리 보여야 뚫린 것. 칸 크기와 자세 오차(약 0.13 m)보다 크다
RAY_GAP = 0.15         # m, 칸에서 이 안을 지난 광선만 증거. 멀리서는 방향 칸 하나가 옆 물체까지 덮는다
PRESENT_DIST = 0.3     # m, 스캔 점이 이 안에 있으면 그 칸은 아직 있다
PRESENT_WEIGHT = 5     # "있음" 한 번이 지우는 뚫림 표. 가는 책상 다리는 가끔만 맞는다
THROUGH_VOTES = 10     # 뚫림 표가 이만큼 쌓이면 없어진 것
MIN_PERIOD = 1.0       # s, 스캔을 초당 하나만 처리
PUBLISH_PERIOD = 5.0   # s
MIN_INLIER = 0.9       # 위치 추정기의 inlier_ratio. 맞는 위치에서는 0.948 이상, 0.63 m 틀렸을 때 0.42였다(2026-12-26 실기)
TRUST_HOLD = 5.0       # s, 이만큼 내내 좋아야 위치를 믿는다. 시작 직후와 위치를 다시 잡은 직후를 뺀다
START_FLOOR = (-0.60, -0.03)  # m, 로봇이 출발한 바닥의 높이 구간. grid_map_node.py와 같다
START_RADIUS, START_TOL = 3.0, 0.06  # m, grid_map_node.py와 같다
PLANE_BAND, MAX_SLOPE, MIN_PLANE_TILES = 0.10, 0.03, 10  # grid_map_node.py와 같다
MIN_TILE_POINTS = 20          # grid_map_node.py와 같다
MIN_FLOOR_POINTS = 100        # 2 cm 층에 점이 이만큼은 있어야 바닥. grid_map_node.py와 같다
STATUS_MAX_AGE = 1.0   # s, 상태가 이보다 오래 끊기면 믿지 않는다. 평소 간격 0.1 s, 실기에서 가장 길 때 0.73 s


def due(next_due, now):
    """grid_map_node.py의 due()와 같다: 처리할 차례면 다음 예정 시각, 아니면 None."""
    if now < next_due - 0.02:
        return None
    return max(next_due + MIN_PERIOD, now)


class PoseTrust:
    """위치 추정기의 판정으로 지금 위치를 믿어도 되는지 본다. 시각은 상태를 받은 time.monotonic()."""

    def __init__(self):
        self.last = -np.inf     # 마지막 상태를 받은 시각
        self.good_since = None  # 좋은 상태가 끊기지 않고 이어진 시작 시각

    def on_status(self, accepted, inlier_ratio, now):
        if not (accepted and inlier_ratio >= MIN_INLIER):  # 값이 NaN이어도 믿지 않는다
            self.good_since = None
        elif self.good_since is None or now - self.last >= STATUS_MAX_AGE:
            self.good_since = now
        self.last = now

    def trusted(self, now):
        return (self.good_since is not None and now - self.last < STATUS_MAX_AGE
                and now - self.good_since >= TRUST_HOLD)


def _tile_key(xy):
    t = np.floor(xy).astype(np.int64)  # 1 m 타일
    return t[:, 0] * 1_000_003 + t[:, 1]


def base_floor(p):
    """grid_map_node.py의 base_floor()와 같다: (출발한 바닥 z, 지도 전체에서 가장 촘촘한 층의 z)."""
    edges = np.arange(-3, 1, 0.02)
    hist, z = np.histogram(p[:, 2], bins=edges)[0], edges[:-1] + 0.01
    near = np.histogram(p[np.hypot(p[:, 0], p[:, 1]) <= START_RADIUS, 2], bins=edges)[0]
    near[(edges[:-1] < START_FLOOR[0] - 0.001) | (edges[1:] > START_FLOOR[1])] = 0
    densest = best = hist.argmax()
    if near.max() >= MIN_FLOOR_POINTS:
        best = np.where(np.abs(z - z[near.argmax()]) < START_TOL + 0.001, hist, 0).argmax()
    return z[best], z[densest]


def floor_plane(p, base):
    """grid_map_node.py의 floor_plane()과 같다: 출발한 바닥을 따라가는 평면 z = a x + b y + c의 (a, b, c)."""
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
    """grid_map_node.py의 fit_floor()와 같은 방식: (전역 바닥 z, 정렬된 타일 키, 타일별 바닥 z, 가장 촘촘한 층의 z, 바닥 평면)."""
    base, densest = base_floor(p)
    plane = floor_plane(p, base)
    low = p[np.abs(p[:, 2] - p[:, :2] @ plane[:2] - plane[2]) < 0.3]
    key = _tile_key(low[:, :2])
    order = np.lexsort((low[:, 2], key))
    tiles, start, count = np.unique(key[order], return_index=True, return_counts=True)
    ok = count >= MIN_TILE_POINTS
    return base, tiles[ok], low[order, 2][start[ok] + (count[ok] * 0.2).astype(int)], densest, plane


def _directions(p, origin):
    """원점에서 본 (거리, 단위 방향, 방향 칸 [고도, 방위])."""
    d = p - origin
    r = np.linalg.norm(d, axis=1)
    u = d / np.maximum(r, 1e-6)[:, None]
    el = (np.degrees(np.arcsin(np.clip(u[:, 2], -1, 1))) + 90) / BIN_DEG
    az = (np.degrees(np.arctan2(u[:, 1], u[:, 0])) + 180) / BIN_DEG
    rows, cols = int(180 / BIN_DEG), int(360 / BIN_DEG)
    return r, u, (np.minimum(el.astype(int), rows - 1), az.astype(int) % cols)


class _View:
    """스캔 하나로 칸마다 뚫렸는지, 아직 있는지를 본다. solid는 바닥이 아닌 점."""

    def __init__(self, p, solid, origin):
        self.origin, self.solid = origin, solid
        self.r, u, cell = _directions(p, origin)
        shape = (int(180 / BIN_DEG), int(360 / BIN_DEG))
        nearest, farthest = np.full(shape, np.inf), np.zeros(shape)
        np.minimum.at(nearest, (cell[0][solid], cell[1][solid]), self.r[solid])
        np.maximum.at(farthest, cell, self.r)
        self.nearest = minimum_filter(nearest, 3, mode=("nearest", "wrap"))
        self.farthest = maximum_filter(farthest, 3, mode=("nearest", "wrap"))
        self.rays = cKDTree(u)
        self.points = cKDTree(p[solid])

    def through(self, q):
        """q를 지나 MARGIN보다 더 멀리 간 광선이 있고, 둘레 방향에 더 가까운 물체가 없는 칸."""
        r, u, cell = _directions(q, self.origin)
        out = ((r > MIN_RANGE) & (r < MAX_RANGE)
               & (self.nearest[cell] > r + MARGIN) & (self.farthest[cell] > r + MARGIN))
        i = np.flatnonzero(out)
        if len(i) == 0:
            return out
        # 방향 표는 거친 거름망이다(머리 위에서는 방위 칸이 좁아진다). 남은 칸만 실제 광선 각도로 다시 본다
        gap, ray = self.rays.query(u[i], k=8, distance_upper_bound=np.radians(1.5 * BIN_DEG))
        found = np.isfinite(gap)
        ray = np.where(found, ray, 0)
        beyond = self.r[ray] > r[i, None] + MARGIN
        passed = found & beyond & (gap * r[i, None] < RAY_GAP)
        blocked = found & ~beyond & self.solid[ray]
        out[i] = passed.any(axis=1) & ~blocked.any(axis=1)
        return out

    def present(self, q):
        return np.isfinite(self.points.query(q, distance_upper_bound=PRESENT_DIST)[0])


class ChangeTracker:
    """고정된 기준 지도에 대한 변경 층. 기준 지도는 읽기만 한다."""

    def __init__(self, map_xyz):
        self.floor = fit_floor(map_xyz)
        solid = map_xyz[self._height(map_xyz) > FLOOR_H]
        # 바닥은 뺀 지도와 비교한다. 바닥까지 넣으면 바닥에서 0.5 m 안쪽의 낮은 새 물건을 찾지 못한다
        self.tree = cKDTree(solid, balanced_tree=False)
        _, inverse, count = np.unique(np.floor(solid / VOXEL).astype(np.int64), axis=0,
                                      return_inverse=True, return_counts=True)
        inverse = inverse.ravel()
        # 칸 중심 대신 칸 안 점들의 평균으로 판단한다: 벽면에서 최대 0.1 m 더 정확하다
        self.voxels = np.stack([np.bincount(inverse, solid[:, k]) for k in range(3)], axis=1) / count[:, None]
        self.votes = np.zeros(len(self.voxels), np.int16)
        self.gone = np.zeros(len(self.voxels), bool)
        self.seen = {}  # 지도에 없던 칸 (ix, iy, iz) → [맞은 횟수, 처음 시각, 마지막 시각, 뚫림 표]
        self.updates = 0
        self.map_match = float("nan")  # 알림용. 위치가 맞아도 지도에 없는 구조물이 많으면 낮다(실측 0.43)

    def _height(self, p):
        _, tiles, tile_z, _, plane = self.floor
        z0 = p[:, :2] @ plane[:2] + plane[2]
        if len(tiles):
            key = _tile_key(p[:, :2])
            i = np.clip(np.searchsorted(tiles, key), 0, len(tiles) - 1)
            hit = tiles[i] == key
            z0[hit] = tile_z[i[hit]]
        return p[:, 2] - z0

    def update(self, scan, origin, now):
        """스캔 하나를 반영한다. 위치가 맞는지는 보지 않는다: 부르는 쪽이 PoseTrust로 거른다."""
        r = np.linalg.norm(scan - origin, axis=1)
        scan, r = scan[r > MIN_RANGE], r[r > MIN_RANGE]
        solid = self._height(scan) > FLOOR_H
        off_map = np.zeros(len(scan), bool)
        off_map[solid] = np.isinf(self.tree.query(scan[solid], distance_upper_bound=MATCH_DIST)[0])
        self.map_match = 1 - off_map[solid].mean() if solid.any() else float("nan")
        self.updates += 1
        view = _View(scan, solid, origin)
        self._update_removed(view)
        self._update_added(view, scan[off_map & (r < MAX_RANGE)], now)

    def _update_removed(self, view):
        near = np.flatnonzero((np.abs(self.voxels - view.origin) < MAX_RANGE).all(axis=1))
        through = view.through(self.voxels[near])
        check = through | (self.votes[near] > 0)  # 표가 없는 칸은 "있음"을 확인해도 바뀔 것이 없다
        i, through = near[check], through[check]
        if len(i) == 0:
            return
        present = view.present(self.voxels[i])
        votes = np.where(present, self.votes[i] - PRESENT_WEIGHT, self.votes[i] + through)
        self.votes[i] = np.clip(votes, 0, THROUGH_VOTES)
        # 켜질 때는 가득 차야 하고 꺼질 때는 0이어야 한다: 점 하나로 깜박이지 않게 한다
        self.gone[i] = np.where(self.gone[i], votes > 0, votes >= THROUGH_VOTES)

    def _update_added(self, view, points, now):
        for key in map(tuple, np.unique(np.floor(points / VOXEL).astype(int), axis=0).tolist()):
            entry = self.seen.setdefault(key, [0, now, now, 0])
            entry[0] += 1
            entry[2] = now
        if not self.seen:
            return
        centers = (np.array(list(self.seen)) + 0.5) * VOXEL
        through, present = view.through(centers), view.present(centers)
        for key, t, p in zip(list(self.seen), through.tolist(), present.tolist()):
            entry = self.seen[key]
            entry[3] = max(entry[3] - PRESENT_WEIGHT, 0) if p else entry[3] + t
            if entry[3] >= THROUGH_VOTES or (now - entry[2] > STALE and not self._is_added(entry)):
                del self.seen[key]

    @staticmethod
    def _is_added(entry):
        return entry[0] >= ADD_HITS and entry[2] - entry[1] >= ADD_SPAN

    def removed(self):
        return (np.floor(self.voxels[self.gone] / VOXEL) + 0.5) * VOXEL

    def added(self):
        keys = [k for k, entry in self.seen.items() if self._is_added(entry)]
        return (np.array(keys, float).reshape(-1, 3) + 0.5) * VOXEL

    def candidates(self):
        return len(self.seen) - len(self.added())


def _cast(rng, origin, n, room, boxes):
    """방(lo, hi) 안에서 무작위 방향으로 쏜 광선이 처음 닿는 점. 거리 잡음 1 cm."""
    d = rng.normal(size=(n, 3))
    d /= np.linalg.norm(d, axis=1)[:, None]
    t = (np.where(d > 0, room[1], room[0]) - origin) / d
    t = t.min(axis=1)
    for lo, hi in boxes:
        a, b = (np.array(lo) - origin) / d, (np.array(hi) - origin) / d
        enter, leave = np.minimum(a, b).max(axis=1), np.maximum(a, b).min(axis=1)
        t = np.where((enter > 0) & (enter < leave), np.minimum(t, enter), t)
    return origin + d * (t + rng.normal(0, 0.01, n))[:, None]


def self_test():
    rng = np.random.default_rng(0)
    level = lambda z, n, x=0: np.c_[np.full(n, x), np.zeros(n), z + rng.normal(0, 0.003, n)]  # noqa: E731
    for heights, floor, densest in (([level(-0.41, 5000)], -0.41, -0.41),  # 평평한 바닥
                                    ([level(-0.43, 5000), level(-0.41, 50000, 5)], -0.41, -0.41),  # 출발한 곳만 2 cm 낮음
                                    ([level(-0.41, 5000), level(-0.27, 9000, 5), level(-1.01, 50000, 5)],
                                     -0.41, -1.01),  # 무대, 홀의 탁자 상판, 홀 바닥
                                    ([level(-0.41, 99), level(-1.01, 50000)], -1.01, -1.01)):  # 출발 높이에 바닥이 없음
        assert np.allclose(base_floor(np.concatenate(heights)), (floor, densest), atol=0.011), (floor, densest)
    xy = rng.uniform([-3, -5], [60, 5], (100000, 2))  # 60 m까지 1.5%로 올라가는 바닥: 끝에서도 바닥은 빠져야 한다
    sloped = ChangeTracker(np.concatenate([np.c_[xy, -0.41 + 0.015 * xy[:, 0]], [[50.0, 0.0, 0.84]]]))
    assert len(sloped.voxels) == 1, len(sloped.voxels)  # 바닥 위 0.5 m의 점 하나만 남는다
    room = np.array([[-6.0, -4, -0.4], [6, 4, 2.8]])
    box_a = ([1.0, 1.0, -0.4], [2.0, 2.0, 0.8])
    box_b = ([-2.5, -2.0, -0.4], [-1.9, -1.4, 0.7])
    low_b = ([2.5, -2.5, -0.4], [3.1, -1.9, 0.0])  # 바닥에서 0.4 m: 바닥 때문에 놓치지 않아야 한다
    person = ([-0.3, 2.0, -0.4], [0.2, 2.4, 1.3])
    spots = np.array([[-4.0, 0, 0.05], [0, -0.5, 0.05], [4.0, 0.5, 0.05], [0, 3.2, 0.05], [3.0, -3.2, 0.05]])
    world = np.concatenate([_cast(rng, s, 25000, room, [box_a]) for s in spots])
    before = world.copy()

    def run(tracker, start, seconds, boxes):
        for t in range(start, start + seconds):
            origin = spots[t % len(spots)]
            tracker.update(_cast(rng, origin, 4000, room, boxes), origin, float(t))
        return start + seconds

    def inside(p, *boxes):
        return np.any([((p > np.array(lo) - 0.15) & (p < np.array(hi) + 0.15)).all(axis=1) for lo, hi in boxes], axis=0)

    def report(name, tracker):
        print(f"{name}: removed {len(tracker.removed())}, added {len(tracker.added())}, "
              f"candidates {tracker.candidates()}, updates {tracker.updates}")

    same = ChangeTracker(world)
    run(same, 0, 120, [box_a])
    report("1 unchanged", same)
    assert same.updates == 120 and len(same.removed()) == 0 and len(same.added()) == 0

    gone = ChangeTracker(world)
    t = run(gone, 0, 80, [])
    report("2 box A gone", gone)
    a_voxels = inside(gone.voxels, box_a).sum()
    assert inside(gone.removed(), box_a).all(), "walls and floor must stay"
    assert len(gone.removed()) > 0.8 * a_voxels, (len(gone.removed()), a_voxels)
    run(gone, t, 40, [box_a])
    report("2b box A back", gone)
    assert len(gone.removed()) == 0

    new = ChangeTracker(world)
    t = run(new, 0, 50, [box_a, box_b, low_b])
    assert len(new.added()) == 0, "too early"
    t = run(new, t, 50, [box_a, box_b, low_b])
    report("3 boxes B new", new)
    for box in (box_b, low_b):
        assert inside(new.added(), box).sum() >= 10, box
    assert inside(new.added(), box_b, low_b).all() and len(new.removed()) == 0

    walker = ChangeTracker(world)
    t = run(walker, 0, 15, [box_a, person])
    assert walker.candidates() > 0
    run(walker, t, 100, [box_a])
    report("4 person for 15 s", walker)
    assert len(walker.added()) == 0 and walker.candidates() == 0 and len(walker.removed()) == 0

    trust = PoseTrust()

    def feed(start, seconds, accepted=True, inlier=0.96):
        """10 Hz 상태를 넣고, 마지막 상태를 받은 시각을 돌려준다."""
        for now in start + np.arange(round(seconds * 10)) / 10:
            trust.on_status(accepted, inlier, now)
        return now

    assert not trust.trusted(0.0), "no status yet"
    feed(0, 5)
    assert not trust.trusted(4.9)
    trust.on_status(True, 0.96, 5.0)
    assert trust.trusted(5.0)
    for accepted, inlier in ((False, 0.96), (True, 0.6), (True, float("nan"))):
        now = feed(trust.last + 0.1, 6)
        assert trust.trusted(now)
        trust.on_status(accepted, inlier, now + 0.1)
        assert not trust.trusted(now + 0.1)
        assert not trust.trusted(feed(now + 0.2, 4.9)) and trust.trusted(feed(now + 5.1, 0.3))
    now = trust.last
    assert trust.trusted(now + 0.9) and not trust.trusted(now + 1.1), "statuses stopped"
    assert not trust.trusted(feed(now + 3, 4)) and trust.trusted(feed(now + 7, 1.2)), "5 s again after a gap"
    print("5 pose trust: ok")

    run(new, t, 60, [box_a])
    report("6 boxes B taken away", new)
    assert len(new.added()) == 0 and len(new.removed()) == 0
    floor_only = _cast(rng, spots[1], 4000, room, [])
    new.update(floor_only[floor_only[:, 2] < -0.35], spots[1], float(t + 60))  # 바닥만 보여도 죽지 않는다
    assert np.array_equal(world, before), "the reference map must not change"

    hall = np.array([[-20.0, -15, -0.4], [20, 15, 7.6]])
    spots = np.array([[x, y, 0.05] for x in (-12, 0, 12) for y in (-8, 8)], float)
    shelves = [([x, -3, -0.4], [x + 1, 3, 2]) for x in (-15.0, -5, 5, 15)]
    big = ChangeTracker(np.concatenate([_cast(rng, s, 50000, hall, shelves) for s in spots]))
    for name, boxes in (("unchanged", shelves), ("shelves gone", [])):
        took = []
        for t in range(12):
            scan = _cast(rng, spots[t % 6], 7000, hall, boxes)
            start = time.perf_counter()
            big.update(scan, spots[t % 6], float(t))
            took.append((time.perf_counter() - start) * 1000)
        print(f"one update, 7000 scan and 300000 map points ({len(big.voxels)} voxels), {name}: "
              f"median {np.median(took):.0f} ms, max {max(took):.0f} ms")
    print("self-test ok")


def run_node():
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    from tf2_ros import Buffer, TransformException, TransformListener
    from tf2_sensor_msgs.tf2_sensor_msgs import do_transform_cloud

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

    def xyz(msg):
        p = point_cloud2.read_points_numpy(msg, field_names=("x", "y", "z")).astype(float)
        return p[np.isfinite(p).all(axis=1)]

    class MapChange(Node):
        def __init__(self):
            super().__init__("map_change")
            self.tracker = None
            self.trust = PoseTrust()
            self.skipped = 0  # 위치를 믿을 수 없어 쓰지 않은 스캔
            self.scan_due = -np.inf  # 다음에 처리할 예정 시각 (time.monotonic)
            self.added_pub = self.create_publisher(PointCloud2, "/quad_map_changes/added", latched)
            self.removed_pub = self.create_publisher(PointCloud2, "/quad_map_changes/removed", latched)
            self.create_subscription(PointCloud2, "/initial_map", self.on_map, latched)

        def on_map(self, msg):
            p = xyz(msg)
            if len(p) < 1000:
                return
            first = self.tracker is None
            self.tracker = ChangeTracker(p)  # 지도가 새로 오면 변경 층도 처음부터 시작한다
            floor, densest = self.tracker.floor[0], self.tracker.floor[3]
            self.get_logger().info(
                f"reference map: {len(p)} points, {len(self.tracker.voxels)} voxels above the floor, floor z {floor:.2f} m"
                + (f" (where the robot started; the densest layer of the map, z {densest:.2f} m, is NOT used)"
                   if floor != densest else ""))
            if first:  # 저장 지도가 없는 지도 작성 모드에서는 스캔과 TF를 받는 비용도 내지 않는다
                self.tf = Buffer()
                self.tf_listener = TransformListener(self.tf, self)
                self.create_subscription(DiagnosticArray, "/alignment_status", self.on_status, 10)
                # raw: 초당 10개 중 처리할 1개만 역직렬화한다
                self.create_subscription(PointCloud2, "/glim_ros/aligned_points_corrected", self.on_scan,
                                         qos_profile_sensor_data, raw=True)
                self.create_timer(PUBLISH_PERIOD, self.publish)

        def on_status(self, msg):
            for status in msg.status:
                if status.name.endswith("/alignment"):
                    inlier = next((v.value for v in status.values if v.key == "inlier_ratio"), "nan")
                    self.trust.on_status(status.message == "ok", float(inlier), time.monotonic())

        def on_scan(self, raw):
            next_due = due(self.scan_due, time.monotonic())
            if next_due is None:
                return
            self.scan_due = next_due
            if not self.trust.trusted(time.monotonic()):
                self.skipped += 1
                return
            msg = deserialize_message(raw, PointCloud2)
            # GLIM은 map이라고 표시하지만 점은 odom 좌표다 (grid_map_node.py의 on_scan과 같다)
            msg.header.frame_id = "odom"
            try:
                p = xyz(do_transform_cloud(msg, self.tf.lookup_transform("map", "odom", rclpy.time.Time())))
                # shortcut: 최신 TF라 스캔보다 0.1~0.2 s 늦다(0.4 m/s에서 최대 8 cm), 더 빨리 걸으면 스캔 시각으로 조회
                o = self.tf.lookup_transform("map", "livox_frame", rclpy.time.Time()).transform.translation
            except TransformException:  # 위치를 아직 못 찾았다
                return
            if len(p) >= 100:
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                self.tracker.update(p, np.array([o.x, o.y, o.z]), stamp)

        def publish(self):
            tracker = self.tracker
            header = Header(frame_id="map", stamp=self.get_clock().now().to_msg())
            added, removed = tracker.added(), tracker.removed()
            self.added_pub.publish(point_cloud2.create_cloud_xyz32(header, added.astype(np.float32)))
            self.removed_pub.publish(point_cloud2.create_cloud_xyz32(header, removed.astype(np.float32)))
            self.get_logger().info(
                f"added {len(added)}, removed {len(removed)}, candidates {tracker.candidates()}, "
                f"updates {tracker.updates}, scans skipped (pose not trusted) {self.skipped}, "
                f"non-floor scan points within {MATCH_DIST} m of the map {tracker.map_match:.0%} (not a pose check)")
            silent = time.monotonic() - self.trust.last
            if silent >= STATUS_MAX_AGE:
                self.get_logger().warning(
                    "no /alignment_status " + ("received yet" if np.isinf(silent) else f"for {silent:.0f} s")
                    + ": the pose cannot be trusted, so no scan is used. Is the localizer running?")

    rclpy.init()
    try:
        rclpy.spin(MapChange())
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C 또는 launch의 종료 신호
        pass


if __name__ == "__main__":
    self_test() if "--self-test" in sys.argv else run_node()
