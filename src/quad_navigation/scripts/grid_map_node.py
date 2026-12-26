#!/usr/bin/env python3
"""3D SLAM 출력을 Nav2가 쓰는 2D 입력으로 바꾼다.

  /map_3d (GLIM 전역 지도)                → /map (OccupancyGrid, 정적 지도)
  /glim_ros/aligned_points_corrected (현재 스캔) → /nav/obstacle_points (장애물 높이 구간의 점만)
  /nav/depth/points (RealSense 뎁스, depth_obstacles.launch.py) → /nav/depth_obstacle_points (같은 높이 구간)

바닥 위 BAND 높이 구간에 점이 있는 칸은 장애물, 바닥 점만 있는 칸은 빈 공간, 나머지는 미확인이다.
바닥 높이는 1 m 타일마다 따로 잡는다(지도가 멀리서 5~15 cm 기울어 전역 상수 하나로는 먼 바닥이 장애물로 찍힌다).

저장 지도 위치 추정(scripts/run_localization.sh) 중에는 /map_3d 대신 위치 추정기가 불러온 /initial_map을 쓰고,
GLIM 오도메트리 좌표(odom)로 나오는 스캔을 TF로 map 좌표로 옮긴 뒤 같은 처리를 한다.

  grid_map_node.py                      ROS 노드로 실행
  grid_map_node.py --ply map.ply out.png   저장된 지도를 격자 그림으로 (ROS 없이)
  grid_map_node.py --self-test
"""
import sys
import time

import numpy as np

RES = 0.10           # m, 격자 한 칸. GLIM 지도 점 간격(0.2 m)보다 잘게 나눠도 얻는 것이 없다
TILE = 1.0           # m, 바닥 높이를 따로 잡는 타일
BAND = (0.15, 0.80)  # m, 바닥 위 이 구간의 점이 장애물. 로봇 키(약 0.5 m)보다 높은 것은 지나갈 수 있다
FLOOR_TOL = 0.08     # m, 바닥 점으로 보는 두께
MIN_TILE_POINTS = 20
MIN_PERIOD = 0.2     # s, 입력마다 초당 5번까지만 처리. Nav2 지역 costmap이 5 Hz로 갱신하며 최신 관측만 쓴다(nav2.yaml)


def due(next_due, now):
    """처리할 차례면 다음 예정 시각, 건너뛸 메시지면 None. 출력은 min(입력, 5 Hz)이다.

    마지막 처리 시각이 아니라 예정 시각에 주기를 더해, 8~9 Hz 입력도 4 Hz로 떨어지지 않고 5 Hz가 나온다.
    0.02 s는 지터 여유다. max는 입력이 끊겼다 돌아올 때 밀린 몫을 몰아서 처리하지 않게 한다."""
    if now < next_due - 0.02:
        return None
    return max(next_due + MIN_PERIOD, now)


def fit_floor(p):
    """(전역 바닥 z, 정렬된 타일 키, 타일별 바닥 z). 전역 값은 map_preview.py와 같은 방식이다."""
    hist, edges = np.histogram(p[:, 2], bins=np.arange(-3, 1, 0.02))
    base = edges[hist.argmax()] + 0.01  # 가장 촘촘한 낮은 수평층
    low = p[np.abs(p[:, 2] - base) < 0.3]
    key = _tile_key(low[:, :2])
    order = np.lexsort((low[:, 2], key))
    key, z = key[order], low[order, 2]
    tiles, start, count = np.unique(key, return_index=True, return_counts=True)
    ok = count >= MIN_TILE_POINTS
    # 20 백분위: 타일에 섞인 벽 아랫부분과 낮은 물체가 바닥 값을 끌어올리지 않게 한다
    return base, tiles[ok], z[start[ok] + (count[ok] * 0.2).astype(int)]


def _tile_key(xy):
    t = np.floor(xy / TILE).astype(np.int64)
    return t[:, 0] * 1_000_003 + t[:, 1]


def classify(p, floor):
    """점마다 (장애물 여부, 바닥 여부)."""
    base, tiles, tile_z = floor
    z0 = np.full(len(p), base)
    if len(tiles):
        key = _tile_key(p[:, :2])
        i = np.clip(np.searchsorted(tiles, key), 0, len(tiles) - 1)
        hit = tiles[i] == key
        z0[hit] = tile_z[i[hit]]
    h = p[:, 2] - z0
    return (h > BAND[0]) & (h < BAND[1]), np.abs(h) <= FLOOR_TOL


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
        cell = np.floor((p[mask, :2] - lo) / RES).astype(int)
        cell = cell[((cell >= 0) & (cell < shape[::-1])).all(axis=1)]
        grid[cell[:, 1], cell[:, 0]] = value
    occupied = grid == 100
    # 홀로 떨어진 장애물 칸(지도 작성 중 지나간 사람, 반사 잡음)은 지운다. 실제 장애물은 실시간 스캔 층이 다시 찍는다
    grid[occupied & (_count3x3(occupied) < 2)] = 0
    # 지도 점 간격(0.2 m)이 칸보다 넓어 바닥에 구멍이 난다: 바닥 칸 옆의 미확인 칸은 빈 공간으로 메운다
    grid[(grid == -1) & (_count3x3(grid == 0) >= 2)] = 0
    return grid, lo


def _count3x3(mask):
    """칸마다 자신을 포함한 3x3 이웃 중 참인 칸의 수."""
    padded = np.pad(mask.astype(np.int16), 1)
    h, w = mask.shape
    return sum(padded[dy:dy + h, dx:dx + w] for dy in range(3) for dx in range(3))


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
    print("self-test ok")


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
            self.create_subscription(PointCloud2, "/initial_map", self.on_map, latched)
            self.create_subscription(PointCloud2, "/glim_ros/aligned_points_corrected", self.on_scan,
                                     qos_profile_sensor_data)
            self.create_subscription(PointCloud2, "/nav/depth/points", self.on_depth, qos_profile_sensor_data)

        def on_map(self, msg):
            p = xyz(msg)
            p = p[np.isfinite(p).all(axis=1)]
            if len(p) >= 1000:
                self.floor = fit_floor(p)
                self.publish_map(p, self.floor, msg.header, "global map")

        def in_map(self, msg):
            """(map 좌표 헤더, 유한한 점). 바닥 높이는 map 좌표로 잡혀 있다. 위치를 아직 못 찾았으면 (None, None)."""
            if msg.header.frame_id != "map":
                try:
                    msg = do_transform_cloud(
                        msg, self.tf.lookup_transform("map", msg.header.frame_id, rclpy.time.Time()))
                except TransformException:
                    return None, None
            p = xyz(msg)
            return msg.header, p[np.isfinite(p).all(axis=1)]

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
                    self.publish_map(p, floor, header, "current scan only")
                self.scans += 1
            self.scan_floor = floor
            obstacle, _ = classify(p, floor)
            self.obstacle_pub.publish(point_cloud2.create_cloud_xyz32(header, p[obstacle].astype(np.float32)))

        def on_depth(self, msg):
            next_due = due(self.depth_due, time.monotonic())
            if next_due is None:
                return
            self.depth_due = next_due
            header, p = self.in_map(msg)
            if p is None or self.scan_floor is None:
                return
            obstacle, _ = classify(p, self.scan_floor)
            self.depth_pub.publish(point_cloud2.create_cloud_xyz32(header, p[obstacle].astype(np.float32)))

        def publish_map(self, p, floor, header, source):
            grid, lo = to_grid(p, floor)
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
                f"/map from {source}: {grid.shape[1]}x{grid.shape[0]} cells, floor z {floor[0]:.2f} m, "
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
              f"floor z {floor[0]:.2f} m ({len(floor[1])} tiles), occupied {(grid == 100).sum()}, free {(grid == 0).sum()}")
    else:
        run_node()


if __name__ == "__main__":
    main()
