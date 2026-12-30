"""Định vị nhiều TurtleBot 4 thật trên một bản đồ quét chung và hiển thị trên RViz.

Cách làm theo pallet_localization mà repo turtlebot4_zenoh_setup triển khai (bản gốc: github.com/longnp54/localizer-tool):
    1. Lúc đầu: tìm vị trí trên TOÀN bản đồ từ một lần quét LiDAR, không cần đặt robot đúng chỗ.
       Phòng gần đối xứng nên có thể có hai vị trí giống nhau: gộp điểm qua nhiều lần quét
       (robot di chuyển thì dễ phân biệt hơn), vẫn mơ hồ thì chờ 2D Pose Estimate, không đoán bừa.
    2. Sau đó: EKF = dự đoán bằng odom, hiệu chỉnh bằng khớp tia LiDAR vào mép tường.
    3. Mất dấu (bị nhấc đi chỗ khác) thì quay lại bước 1.
Khác bản gốc: chạy trên laptop, một node cho mọi robot. Node KHÔNG điều khiển robot.

Vào : /<robot>/scan, /<robot>/odom, /fms/initialpose (2D Pose Estimate của RViz),
      /fms/<robot>/initialpose (đặt vị trí đúng một robot, dashboard dùng)
Ra  : /fms/<robot>/pose, /fms/<robot>/loc (JSON: note, match), /fms/<robot>/scan_map, /fms/robots (marker), /fms/map, /fms/lanes
      /<robot>/tf: map -> odom, thay cho AMCL (tắt bằng publish_tf:=false)
"""
import json
import math
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import ColorRGBA, Header, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from fms_digital_twin import twin_config as tc
from fms_digital_twin.scan_match import WallMap, compose, inverse, scan_points
from fms_digital_twin.twin_config import wrap

ACCEPT = 0.60           # điểm trung bình tối thiểu của kết quả tìm toàn bản đồ
MARGIN = 0.10           # phải hơn vị trí khả dĩ thứ hai ít nhất mức này
MIN_VOTES = 3           # số lần quét phải cùng ủng hộ, trừ khi kết quả rất rõ
SURE, SURE_MARGIN = 0.80, 0.25
MAX_VOTES = 10
TRACK_MIN = 0.35        # đang bám mà tỉ lệ khớp dưới mức này là xấu
LOST_COUNT = 10         # số lần quét xấu liên tiếp thì coi như mất dấu
JUMP, JUMP_YAW = 0.25, math.radians(12)
DATA_TIMEOUT = 1.0
R_SCAN = np.diag([0.02 ** 2, 0.02 ** 2, 0.01 ** 2])


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def rgba(color, a=1.0):
    return ColorRGBA(r=int(color[1:3], 16) / 255, g=int(color[3:5], 16) / 255, b=int(color[5:7], 16) / 255, a=a)


class Track:
    """Trạng thái định vị của một robot."""

    def __init__(self, name, color):
        self.name, self.color = name, color
        self.odom = deque(maxlen=100)      # (t, (x, y, yaw))
        self.odom_seen = self.scan_seen = -1e9
        self.pending = None                # scan chờ odom cùng thời điểm
        self.pose = None                   # pose tại lần quét gần nhất; None = chưa định vị
        self.P = np.eye(3)
        self.last_odom = None              # odom tại lần quét gần nhất
        self.map_odom = None
        self.match, self.bad = 0.0, 0
        self.last_scan = None              # (pose, x, y) để đo tỉ lệ LiDAR
        self.job = None
        self.hyp = []                      # vị trí khả dĩ: [map->odom, [điểm từng lần quét]]
        self.retry_at = 0.0
        self.hinted = False                # pose vừa lấy từ 2D Pose Estimate
        self.note = 'cho du lieu'

    def odom_at(self, t):
        """Nội suy odom tại thời điểm t; None nếu chưa có mẫu mới hơn t."""
        o = self.odom
        if len(o) < 2 or o[-1][0] < t or o[0][0] > t:
            return None
        for i in range(len(o) - 1, 0, -1):
            (t0, a), (t1, b) = o[i - 1], o[i]
            if t0 <= t <= t1:
                k = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
                return a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1]), wrap(a[2] + k * wrap(b[2] - a[2]))
        return None

    def set_pose(self, pose, odom, std=(0.05, 0.05, 0.03)):
        self.pose, self.last_odom = pose, odom
        self.P = np.diag(np.square(std))
        self.map_odom = compose(pose, inverse(odom))
        self.bad, self.hyp = 0, []

    def lose(self, note):
        self.pose = self.map_odom = self.job = None
        self.hyp = []
        self.retry_at, self.note = 0.0, note

    def vote(self, walls, found, odom, x, y):
        """Chấm mọi vị trí khả dĩ bằng một lần quét mới; trả về [(điểm TB, số lần, pose)] giảm dần."""
        poses = []
        for h in self.hyp:
            guess = compose(h[0], odom)
            z = walls.refine(guess, x, y)
            if z is not None and math.hypot(z[0] - guess[0], z[1] - guess[1]) < JUMP:
                guess = z
            if walls.wall_distance(guess) < 0.05:           # vị trí này đã "đi xuyên tường"
                continue
            h[0] = compose(guess, inverse(odom))
            h[1] = (h[1] + [walls.plausibility(guess, x, y)])[-MAX_VOTES:]
            if all(math.hypot(guess[0] - p[0], guess[1] - p[1]) > 0.4 or abs(wrap(guess[2] - p[2])) > 0.35
                   for _, _, p, _ in poses):
                poses.append((sum(h[1]) / len(h[1]), len(h[1]), guess, h))
        for sc, p in found[:6]:
            if all(math.hypot(p[0] - q[0], p[1] - q[1]) > 0.4 or abs(wrap(p[2] - q[2])) > 0.35 for _, _, q, _ in poses):
                poses.append((sc, 1, p, [compose(p, inverse(odom)), [sc]]))
        poses.sort(key=lambda v: -v[0])
        self.hyp = [v[3] for v in poses[:8]]
        return [v[:3] for v in poses]

    def step(self, walls, odom, x, y):
        """Một bước EKF: dự đoán bằng odom rồi hiệu chỉnh bằng LiDAR."""
        d = compose(inverse(self.last_odom), odom)
        dist, turn = math.hypot(d[0], d[1]), abs(d[2])
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        F = np.array([[1, 0, -s * d[0] - c * d[1]], [0, 1, c * d[0] - s * d[1]], [0, 0, 1]])
        q = 0.05 * dist + 0.002
        self.P = F @ self.P @ F.T + np.diag([q * q, q * q, (0.05 * turn + 0.02 * dist + 0.002) ** 2])
        self.pose, self.last_odom = compose(self.pose, d), odom

        z = walls.refine(self.pose, x, y)
        ok = False
        if z is not None:
            e = np.array([z[0] - self.pose[0], z[1] - self.pose[1], wrap(z[2] - self.pose[2])])
            ok = math.hypot(e[0], e[1]) < JUMP and abs(e[2]) < JUMP_YAW
        self.match = walls.score(z if ok else self.pose, x, y)
        if ok and self.match >= TRACK_MIN:
            K = self.P @ np.linalg.inv(self.P + R_SCAN)
            u = K @ e
            self.pose = (self.pose[0] + u[0], self.pose[1] + u[1], wrap(self.pose[2] + u[2]))
            self.P = (np.eye(3) - K) @ self.P
            self.bad = 0
        else:
            self.bad += 1
        self.map_odom = compose(self.pose, inverse(odom))


class Localizer(Node):
    def __init__(self):
        super().__init__('localizer')
        p = self.declare_parameter
        waypoints = p('waypoints', '').value
        hethong, grid = p('hethong_path', '').value, p('map', 'warehouse_11x8.json').value
        if waypoints:                           # lưới waypoint kiểu central_dispatcher
            path = Path(waypoints).expanduser().resolve()
            grid = yaml.safe_load(path.read_text(encoding='utf-8'))
            scan_map, inside = str((path.parent / grid['map_yaml']).resolve()), grid['cells']['0,0']
            order, lanes = [], self._waypoint_markers(grid)
        else:                                   # lưới HETHONG
            het = tc.find_hethong(hethong or None)
            map_path = tc.resolve_map(het, grid)
            real = tc.load_real(map_path, het)
            scan_map, inside = real['scan_map'], (real['origin_x'], real['origin_y'])
            order, lanes = [v['ns'] for v in real['start_poses'].values()], self._lane_markers(
                tc.load_map(map_path), real, tc.load_axes(map_path, tc.load_map(map_path), real['cell_m']))
        self.publish_tf = bool(p('publish_tf', True).value)
        names = [r.strip().strip('/') for r in p('robots', 'robot1').value.split(',') if r.strip()]
        self.walls = WallMap(scan_map, *inside)
        self.pool = ThreadPoolExecutor(1)       # tìm toàn bản đồ mất cỡ một giây: không chặn việc bám

        # thứ tự màu cố định theo số robot để khớp màu trên dashboard
        order = order or [f'robot{i}' for i in range(1, tc.MAX_ROBOTS + 1)]
        self.tracks, self.pubs = {}, {}
        config = Path(get_package_share_directory('fms_digital_twin')) / 'config'
        self.lidar = {n: tc.lidar_correction(config, n, scan_map) for n in names}
        for i, n in enumerate(names):
            k = order.index(n) if n in order else i
            self.tracks[n] = Track(n, tc.ROBOT_COLORS[k % tc.MAX_ROBOTS])
            self.pubs[n] = (self.create_publisher(PoseWithCovarianceStamped, f'/fms/{n}/pose', 10),
                            self.create_publisher(PointCloud2, f'/fms/{n}/scan_map', 5),
                            self.create_publisher(TFMessage, f'/{n}/tf', 20) if self.publish_tf else None,
                            self.create_publisher(String, f'/fms/{n}/loc', 5))
            self.create_subscription(PoseWithCovarianceStamped, f'/fms/{n}/initialpose',
                                     lambda m, n=n: self._on_initialpose(m, self.tracks[n]), 5)
            self.create_subscription(Odometry, f'/{n}/odom', lambda m, n=n: self._on_odom(n, m), qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{n}/scan', lambda m, n=n: self._on_scan(n, m), qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/fms/initialpose', self._on_initialpose, 5)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_map = self.create_publisher(OccupancyGrid, '/fms/map', latched)
        self.pub_lanes = self.create_publisher(MarkerArray, '/fms/lanes', latched)
        self.pub_robots = self.create_publisher(MarkerArray, '/fms/robots', 5)
        self.pub_map.publish(self._map_msg())
        self.pub_lanes.publish(lanes)
        self.create_timer(0.1, self._show)
        self.create_timer(5.0, self._report)
        self.amcl = set()
        self.get_logger().info(f"Định vị {', '.join(names)} trên {scan_map}, hiệu chỉnh LiDAR: "
                               + '; '.join(f'{n} {v[1]:g} {v[2]:g}' for n, v in self.lidar.items()))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------- dữ liệu vào
    def _on_odom(self, n, m):
        t = self.tracks[n]
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        stamp = Time.from_msg(m.header.stamp).nanoseconds * 1e-9
        if t.odom and stamp <= t.odom[-1][0]:
            if stamp > t.odom[-1][0] - 1.0:
                return                          # bridge gửi lặp hoặc sai thứ tự
            t.odom.clear()                      # đồng hồ robot nhảy lùi: bắt đầu lại
            t.pending = None
        t.odom.append((stamp, (m.pose.pose.position.x, m.pose.pose.position.y, yaw)))
        t.odom_seen = self._now()
        self._process(t)
        if t.map_odom and self.publish_tf and n not in self.amcl and self._now() - t.scan_seen < DATA_TIMEOUT:
            tf = TransformStamped()
            tf.header.stamp = (Time.from_msg(m.header.stamp) + Duration(seconds=0.1)).to_msg()
            tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
            tf.transform.translation.x, tf.transform.translation.y = t.map_odom[:2]
            tf.transform.rotation.z, tf.transform.rotation.w = quat(t.map_odom[2])
            self.pubs[n][2].publish(TFMessage(transforms=[tf]))

    def _on_scan(self, n, m):
        t = self.tracks[n]
        x, y = scan_points(m, self.lidar[n])
        if len(x) < 40:
            return
        t.scan_seen = self._now()
        if t.pending is None or t.scan_seen - t.pending[0] > DATA_TIMEOUT:
            t.pending = (t.scan_seen, Time.from_msg(m.header.stamp).nanoseconds * 1e-9, x, y)
        self._process(t)

    def _on_initialpose(self, m, only=None):
        """2D Pose Estimate: gán cho robot chưa định vị (nếu có), không thì robot gần nhất."""
        q, p = m.pose.pose.orientation, m.pose.pose.position
        guess = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        todo = [t for t in self.tracks.values() if t.pose is None and t.odom]
        if not todo:
            todo = sorted((t for t in self.tracks.values() if t.pose),
                          key=lambda t: math.hypot(t.pose[0] - p.x, t.pose[1] - p.y))
        if only is not None:
            todo = [only] if only.odom else []
        if todo:
            t = todo[0]
            t.job = None
            t.set_pose(guess, t.odom[-1][1], (0.3, 0.3, 0.3))
            t.hinted = True
            self.get_logger().info(f'{t.name}: nhận 2D Pose Estimate ({guess[0]:.2f}, {guess[1]:.2f})')

    # ---------------------------------------------------------------- định vị
    def _process(self, t):
        if t.pending is None:
            return
        _, stamp, x, y = t.pending
        odom = t.odom_at(stamp)
        if odom is None:
            return
        t.pending = None
        if t.pose is None:
            self._search(t, odom, x, y)
        elif t.hinted:       # điểm bấm tay chỉ gần đúng: khớp từ đó
            t.hinted = False
            z = self.walls.refine(t.pose, x, y)
            if z is None or self.walls.plausibility(z, x, y) < TRACK_MIN:
                t.lose('2D Pose Estimate khong khop, chon lai')
                self.get_logger().warn(f'{t.name}: 2D Pose Estimate không khớp LiDAR')
            else:
                t.set_pose(z, odom)
        else:
            t.step(self.walls, odom, x, y)
            t.last_scan = (t.pose, x, y)
            t.note = ''
            if t.bad >= LOST_COUNT:
                t.lose('mat dau, dang tim lai')
                self.get_logger().warn(f'{t.name}: mất dấu, tìm lại trên toàn bản đồ')
        if t.pose:
            self._publish_pose(t, stamp, x, y)

    def _search(self, t, odom, x, y):
        now = self._now()
        if t.job is None:
            if now >= t.retry_at:
                t.job = (self.pool.submit(self.walls.global_search, x, y), odom, x, y)
                t.note = t.note if 'mo ho' in t.note else 'dang tim vi tri'
            return
        if not t.job[0].done():
            return
        job, odom0, x0, y0 = t.job
        t.job, t.retry_at = None, now + 0.5
        ranked = t.vote(self.walls, job.result(), odom0, x0, y0)
        text = '; '.join(f'{s:.0%} tại ({p[0]:.2f}, {p[1]:.2f}, {math.degrees(p[2]):.0f}°)' for s, _, p in ranked[:2])
        best, votes = (ranked[0][0], ranked[0][1]) if ranked else (0.0, 0)
        margin = best - (ranked[1][0] if len(ranked) > 1 else 0.0)
        if (best >= ACCEPT and margin >= MARGIN and votes >= MIN_VOTES) or (best >= SURE and margin >= SURE_MARGIN):
            t.set_pose(compose(ranked[0][2], compose(inverse(odom0), odom)), odom)
            t.match = self.walls.score(t.pose, x, y)
            self.get_logger().info(f'{t.name}: tìm toàn bản đồ -> CHẤP NHẬN sau {votes} lần quét [{text}]')
        elif best < ACCEPT and votes >= MIN_VOTES:
            t.note = 'LiDAR khong khop ban do'
            self.get_logger().warn(f'{t.name}: tìm toàn bản đồ -> KHÔNG KHỚP [{text}]', throttle_duration_sec=10)
        elif votes >= MIN_VOTES:
            t.note = 'mo ho: can 2D Pose Estimate'
            self.get_logger().warn(f'{t.name}: tìm toàn bản đồ -> MƠ HỒ [{text}], hãy dùng 2D Pose Estimate',
                                   throttle_duration_sec=10)

    # ----------------------------------------------------------------- xuất ra
    def _publish_pose(self, t, stamp, x, y):
        header = Header(frame_id='map', stamp=TimeMsg(sec=int(stamp), nanosec=int(stamp % 1 * 1e9)))
        m = PoseWithCovarianceStamped(header=header)
        m.pose.pose.position.x, m.pose.pose.position.y = float(t.pose[0]), float(t.pose[1])
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = quat(t.pose[2])
        cov = np.zeros((6, 6))
        cov[np.ix_([0, 1, 5], [0, 1, 5])] = t.P
        m.pose.covariance = cov.ravel().tolist()
        self.pubs[t.name][0].publish(m)
        c, s = math.cos(t.pose[2]), math.sin(t.pose[2])
        pts = np.stack([t.pose[0] + c * x - s * y, t.pose[1] + s * x + c * y, np.full(len(x), 0.05)], axis=1)
        self.pubs[t.name][1].publish(create_cloud_xyz32(header, pts.astype(np.float32)))

    def _status(self, t):
        now = self._now()
        if now - t.scan_seen > DATA_TIMEOUT:
            return 'khong co scan'
        if now - t.odom_seen > DATA_TIMEOUT:
            return 'khong co odom'
        return t.note

    def _show(self):
        out = MarkerArray()

        def add(ns, kind, x, y, z, scale, color, yaw=0.0, text=''):
            m = Marker(ns=ns, id=len(out.markers), type=kind, action=Marker.ADD, text=text, color=color)
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
            m.pose.orientation.z, m.pose.orientation.w = quat(yaw)
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
            m.lifetime = Duration(seconds=0.5).to_msg()
            out.markers.append(m)

        rows, cols = np.where(self.walls.d > 0)
        left, top = self.walls.ox + cols.min() * self.walls.res, self.walls.oy + rows.max() * self.walls.res
        dead = 0
        for t in self.tracks.values():
            status = self._status(t)
            self.pubs[t.name][3].publish(String(data=json.dumps({'note': status, 'match': round(t.match, 2)})))
            if t.pose is None or t.map_odom is None or not t.odom:
                add('chua_dinh_vi', Marker.TEXT_VIEW_FACING, left + 2.5, top + 0.8 + 0.45 * dead, 0.1, (0, 0, 0.35),
                    rgba(t.color), text=f'{t.name}: {status}')
                dead += 1
                continue
            x, y, yaw = compose(t.map_odom, t.odom[-1][1])
            col = rgba(t.color, 0.4 if status else 0.95)       # mờ = dữ liệu đã cũ
            add('than_xe', Marker.CYLINDER, x, y, 0.05, (0.342, 0.342, 0.1), col)
            add('huong', Marker.ARROW, x, y, 0.13, (0.38, 0.06, 0.06), rgba('#000000'), yaw)
            ev, vec = np.linalg.eigh(t.P[:2, :2])
            r = 6 * np.sqrt(np.maximum(ev, 1e-6))
            add('sai_so_3sigma', Marker.CYLINDER, x, y, 0.01, (r[1], r[0], 0.01), rgba(t.color, 0.3),
                math.atan2(vec[1, 1], vec[0, 1]))
            add('ten', Marker.TEXT_VIEW_FACING, x, y + 0.42, 0.2, (0, 0, 0.24), rgba('#101010'),
                text=f'{t.name}  {status or format(t.match, ".0%")}')
        self.pub_robots.publish(out)

    def _report(self):
        for t in self.tracks.values():
            if self.publish_tf and self.count_publishers(f'/{t.name}/amcl_pose') > 0:
                self.amcl.add(t.name)
                self.get_logger().warn(f'{t.name}: AMCL đang chạy, không phát TF map->odom để khỏi tranh nhau')
            else:
                self.amcl.discard(t.name)
            status = self._status(t)
            if t.pose and not status:
                self.get_logger().info(f'{t.name}: x={t.pose[0]:.2f} y={t.pose[1]:.2f} '
                                       f'yaw={math.degrees(t.pose[2]):.0f}° khớp {t.match:.0%}' + self._scale_text(t))
            else:
                self.get_logger().warn(f'{t.name}: {status}')

    def _scale_text(self, t):
        k = self.walls.scale_error(*t.last_scan) if t.last_scan else None
        return '' if k is None else f', ti le con lech {k:+.1%}'

    def _map_msg(self):
        w = self.walls
        g = OccupancyGrid()
        g.header.frame_id = 'map'
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = w.res
        g.info.height, g.info.width = w.d.shape
        g.info.origin.position.x, g.info.origin.position.y = float(w.ox), float(w.oy)
        g.info.origin.orientation.w = 1.0
        cells = np.where(w.d > 0, 0, np.where(w.d > -0.15, 100, -1)).astype(np.int8)     # chỉ vẽ mép tường
        g.data = cells.ravel().tolist()
        return g

    @staticmethod
    def _marker(i, ns, kind, scale, color, pts):
        m = Marker(ns=ns, id=i, type=kind, action=Marker.ADD, color=color, points=pts)
        m.header.frame_id = 'map'
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = scale
        return m

    def _lane_markers(self, data, r, axes):
        if r.get('stations'):                   # lưới có tên trạm: vẽ mũi tên chiều chạy và nhãn
            frame = (r['origin_x'], r['origin_y'], r['yaw_rad'])
            cells = {(c, k): compose(frame, (x, y, 0.0))[:2] for c, x in enumerate(axes[0]) for k, y in enumerate(axes[1])}
            return self._station_markers(cells, [(tuple(e['from']), tuple(e['to'])) for e in data['directed_edges']],
                                         r['stations'])
        marker = self._marker
        frame = (r['origin_x'], r['origin_y'], r['yaw_rad'])

        def pt(n):
            X, Y, _ = compose(frame, (axes[0][n[0]], axes[1][n[1]], 0.0))
            return Point(x=float(X), y=float(Y), z=0.0)

        lines = [q for e in data['directed_edges'] for q in (pt(e['from']), pt(e['to']))]
        return MarkerArray(markers=[
            marker(0, 'lan_duong', Marker.LINE_LIST, 0.02, rgba('#8a8a8a', 0.8), lines),
            marker(1, 'diem_lay', Marker.CUBE_LIST, 0.16, rgba('#468cf0', 0.6), [pt(n) for n in data['pickup_nodes']]),
            marker(2, 'diem_giao', Marker.SPHERE_LIST, 0.14, rgba('#ffaa3c', 0.6), [pt(n) for n in data['delivery_nodes']])])

    def _waypoint_markers(self, grid):
        """Làn một chiều + trạm của lưới central_dispatcher --directed (cột chẵn đi lên, hàng chẵn đi trái)."""
        cells = {tuple(int(v) for v in k.split(',')): xy for k, xy in grid['cells'].items()}
        edges = [((c, k), n) for c, k in cells
                 for n in ((c, k + (1 if c % 2 == 0 else -1)), (c + (-1 if k % 2 == 0 else 1), k)) if n in cells]
        return self._station_markers(cells, edges, grid['stations'])

    def _station_markers(self, cells, edges, stations):
        out = []

        def add(kind, scale, color, x, y, z, yaw=0.0, text=''):
            m = self._marker(len(out), 'waypoint', kind, scale, rgba(color, 0.9), [])
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), z
            m.pose.orientation.z, m.pose.orientation.w = quat(yaw)
            m.text = text
            out.append(m)
            return m
        for x, y in cells.values():
            add(Marker.SPHERE, 0.08, '#707070', x, y, 0.0)
        for m, n in edges:
            (x, y), (X, Y) = cells[m], cells[n]
            d, yaw = math.hypot(X - x, Y - y), math.atan2(Y - y, X - x)
            for start, length in ((0.0, 0.55 * d), (0.5 * d, 0.5 * d)):     # mũi tên ở giữa làn
                a = add(Marker.ARROW, 0.03, '#6e96dc', x + start * math.cos(yaw), y + start * math.sin(yaw), 0.0, yaw)
                a.scale.x, a.scale.y, a.scale.z = length, 0.03, 0.03
        colors = {'R': '#dc2828', 'P': '#149646', 'C': '#d77800', 'D': '#783cdc'}
        for name, cell in stations.items():
            x, y = cells[tuple(cell)]
            add(Marker.CYLINDER, 0.2, colors.get(name[0], '#707070'), x, y, 0.0).scale.z = 0.02
            add(Marker.TEXT_VIEW_FACING, 0.24, colors.get(name[0], '#707070'), x - 0.25, y - 0.2, 0.1, text=name)
        return MarkerArray(markers=out)


def main():
    rclpy.init()
    node = Localizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.pool.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
