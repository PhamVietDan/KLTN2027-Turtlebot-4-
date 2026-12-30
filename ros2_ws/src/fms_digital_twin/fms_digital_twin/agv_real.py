"""AGV Controller cho TurtleBot 4 THẬT (sim:=real). Chạy trên laptop, mỗi robot một node.

Giữ nguyên giao thức lệnh/phản hồi của agv_controller; chỉ khác tầng dưới:
    pose   : TF map -> base_link (từ localizer, hoặc AMCL thì sai 10-20 cm), node này khớp tia
             LiDAR vào mép tường của bản đồ quét để ra vị trí chính xác, rồi đổi về hệ lưới FMS bằng <map>.real.yaml
    cmd_vel: geometry_msgs/TwistStamped tới /<robot_ns>/cmd_vel
Node đặt ở namespace /fms/<robot> để topic nội bộ FMS không bị Zenoh bridge chuyển
sang robot (bridge chỉ chuyển /<robot>/...).

Robot chỉ ONLINE khi: có pose, LiDAR khớp bản đồ quét, và đang đứng đúng ô xuất phát.
Chưa ONLINE thì mỗi giây báo 'WAIT,<lý do>' (chưa định vị) hoặc 'LOC,<độ khớp>' (đã biết vị trí,
đang ở ngoài ô xuất phát). Khi đó FMS có thể cho robot tự về ô xuất phát:
    'GOTO,<số>,<hướng rad | ->;x,y;x,y;...' : đi theo đường gấp khúc (m, hệ lưới)
    'KEEP'                                  : FMS còn sống; quá KEEP_TIMEOUT không có thì dừng, bỏ việc
    -> 'HOMED,<số>' hoặc 'HOMEFAIL,<số>,<lý do>'
Khi đang chạy, robot tự DỪNG CHỜ (tự chạy tiếp khi hết lý do) nếu: mất định vị, mất LiDAR,
có vật cản phía trước, lệch khỏi làn, LiDAR không còn khớp bản đồ, hoặc trái với AMCL.
Lưu ý: LiDAR 2D ở cao khoảng 19 cm, không thấy vật thấp hơn.
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from fms_digital_twin.agv_controller import AgvController
from fms_digital_twin.scan_match import WallMap, compose, inverse, scan_points, tf_xyyaw
from fms_digital_twin.twin_config import DIR, HEADING_YAW, wrap

CORRIDOR_HALF = 0.22      # nửa bề rộng hành lang kiểm tra vật cản

POSE_TIMEOUT = 0.7        # s
SCAN_TIMEOUT = 1.0        # s
CLEAR_TIME = 0.5          # s phải thông thoáng trước khi chạy tiếp
START_POS_TOL, START_YAW_TOL = 0.20, math.radians(20)
LANE_TOL, LANE_YAW_TOL = 0.20, math.radians(35)
NODE_TOL = 0.35           # xoay tại chỗ không quét thêm diện tích: lệch tâm nút tới mức này vẫn xoay, rồi chạy về vạch
MATCH_ONLINE, MATCH_HOLD = 0.60, 0.35     # tỉ lệ tia LiDAR trúng tường
MATCH_BAD_COUNT = 5
MAX_FIX, MAX_FIX_YAW = 0.15, math.radians(8)   # một lần khớp đổi pose quá mức này là đáng ngờ
AMCL_DISAGREE = 0.40      # m
KEEP_TIMEOUT = 1.5        # s
HOME_HOLD_LIMIT = 5.0     # s bị chặn khi đang về ô xuất phát thì trả việc để FMS tìm đường khác


class RealAgvController(AgvController):
    RATE_HZ = 20.0
    POS_TOL = 0.02
    YAW_TOL = 0.04

    def __init__(self):
        super().__init__()
        p = self.declare_parameter
        self.robot_ns = '/' + p('robot_ns', 'robot1').value.strip('/')
        self.ox = float(p('origin_x', 0.0).value)
        self.oy = float(p('origin_y', 0.0).value)
        self.oyaw = float(p('origin_yaw', 0.0).value)
        self.stop_dist = float(p('stop_distance', 0.36).value)    # từ TÂM robot, m
        self.lidar = tuple(p('lidar_correction', [0.0, 1.0, 0.0]).value)      # xem config/lidar_calibration.yaml
        self.wacc = float(p('angular_accel', 2.0).value)
        seed = bool(p('set_initial_pose', True).value)
        sx, sy = self._to_map(self.px, self.py)
        self.start = (self.px, self.py, self.yaw)
        self.walls = WallMap(p('scan_map', '').value, sx, sy)

        self.map_odom = None              # map -> odom đã tinh chỉnh bằng LiDAR
        self.disagree_since = None        # thời điểm bắt đầu trái với AMCL
        self.pose_stamp = None
        self.pose_seen = self.scan_seen = self.obstacle_seen = -1e9
        self.pending = None               # scan đang chờ TF
        self.match = None
        self.match_bad = 0
        self.reason = None
        self.zeros = 0
        self.home = None                  # việc về ô xuất phát đang làm
        self.keep_seen = -1e9
        self.seed_left = 20 if seed else 0
        self.seeded = not seed

        self.pub_cmd = self.create_publisher(TwistStamped, f'{self.robot_ns}/cmd_vel', 10)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, f'{self.robot_ns}/initialpose', 1)
        self.nomotion = self.create_client(Empty, f'{self.robot_ns}/request_nomotion_update')
        self.create_subscription(LaserScan, f'{self.robot_ns}/scan', self._on_scan, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)   # launch remap /tf -> /<robot>/tf
        self.create_timer(0.5, self._seed_amcl)
        self.create_timer(5.0, self._report_waiting)

    # ------------------------------------------------------------- toạ độ
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _to_map(self, x, y):
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        return self.ox + c * x - s * y, self.oy + s * x + c * y

    def _to_grid(self, X, Y, yaw):
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        dx, dy = X - self.ox, Y - self.oy
        return c * dx + s * dy, -s * dx + c * dy, wrap(yaw - self.oyaw)

    def _update_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            odom = tf_xyyaw(self.tf_buffer.lookup_transform('odom', 'base_link', Time.from_msg(tf.header.stamp)))
        except TransformException:
            return
        stamp = (tf.header.stamp.sec, tf.header.stamp.nanosec)
        if stamp == self.pose_stamp:      # TF không mới lên: để POSE_TIMEOUT phát hiện
            return
        self.pose_stamp, self.pose_seen = stamp, self._now()
        if self.map_odom is None:
            return
        amcl, pose = tf_xyyaw(tf), compose(self.map_odom, odom)
        if math.hypot(amcl[0] - pose[0], amcl[1] - pose[1]) < AMCL_DISAGREE:
            self.disagree_since = None
        elif self.disagree_since is None:
            self.disagree_since = self.pose_seen
        self.px, self.py, self.yaw = self._to_grid(*pose)
        self.have_pose = True
        self._publish_odom(0.0, 0.0)

    # ---------------------------------------------------------- khởi động
    def _seed_amcl(self):
        """Báo AMCL ô xuất phát rồi cho nó so khớp LiDAR tại chỗ (robot đứng yên)."""
        if self.online or self.seed_left <= 0:
            return
        if not self.seeded:
            if self.pub_init.get_subscription_count() == 0 or not self.nomotion.service_is_ready():
                return
            m = PoseWithCovarianceStamped()
            m.header.frame_id = 'map'
            x, y, yaw = self.start
            m.pose.pose.position.x, m.pose.pose.position.y = self._to_map(x, y)
            m.pose.pose.orientation.z = math.sin((yaw + self.oyaw) / 2)
            m.pose.pose.orientation.w = math.cos((yaw + self.oyaw) / 2)
            m.pose.covariance[0] = m.pose.covariance[7] = 0.04
            m.pose.covariance[35] = 0.03
            self.pub_init.publish(m)
            self.seeded = True
        elif self.nomotion.service_is_ready():
            self.nomotion.call_async(Empty.Request())
            self.seed_left -= 1

    def _not_located(self):
        """Như _not_ready nhưng chưa xét có đứng đúng ô xuất phát hay không."""
        now = self._now()
        if now - self.scan_seen > SCAN_TIMEOUT:
            return f'chưa có {self.robot_ns}/scan (bridge tắt, hoặc robot đang trên dock?)'
        if not self.have_pose or now - self.pose_seen > POSE_TIMEOUT:
            return 'chưa có định vị (TF map -> base_link)'
        if self.seed_left > 12:      # đã qua ít nhất 8 lần so khớp
            return 'AMCL đang so khớp'
        if self.match is None or self.match < MATCH_ONLINE:
            return f'LiDAR chỉ khớp {0 if self.match is None else self.match:.0%} bản đồ (cần {MATCH_ONLINE:.0%})'
        return None

    def _not_ready(self):
        """Lý do chưa được ONLINE, None nếu đạt."""
        reason = self._not_located()
        if reason:
            return reason
        x, y, yaw = self.start
        d, a = math.hypot(self.px - x, self.py - y), abs(wrap(self.yaw - yaw))
        if d > START_POS_TOL or a > START_YAW_TOL:
            return (f'không ở ô xuất phát ({self.gx},{self.gy},{self.h}): '
                    f'lệch {d:.2f} m, {math.degrees(a):.0f} độ')
        return None

    def _heartbeat(self):
        if not self.online:
            reason = self._not_located()
            if reason or self.home or self._not_ready():
                self._emit(f'WAIT,{reason}' if reason else f'LOC,{self.match:.2f}')
                return
            self.online = True
            self.get_logger().info(f'{self.robot_ns} ONLINE, LiDAR khớp bản đồ {self.match:.0%}')
        self._emit('ONLINE')

    def _report_waiting(self):
        if not self.online and not self.home:
            self.get_logger().warn(f'{self.robot_ns} chưa sẵn sàng: {self._not_ready()}')

    # --------------------------------------------------------------- LiDAR
    def _on_scan(self, msg):
        x, y = scan_points(msg, self.lidar)
        if len(x) < 20:                   # LiDAR hỏng/bị che: coi như không có scan
            return
        self.scan_seen = self._now()
        if ((x > 0) & (x < self.stop_dist) & (np.abs(y) < CORRIDOR_HALF)).sum() >= 2:
            self.obstacle_seen = self.scan_seen
        if self.pending is None or self.scan_seen - self.pending[0] > SCAN_TIMEOUT:
            self.pending = (self.scan_seen, Time.from_msg(msg.header.stamp), x, y)

    def _match_scan(self):
        """Khớp LiDAR vào bản đồ, dùng pose ĐÚNG LÚC QUÉT để khi quay không bị lệch.

        TF của thời điểm đó thường tới sau scan, nên scan được giữ lại chờ TF.
        """
        if self.pending is None:
            return
        _, stamp, x, y = self.pending
        try:
            odom = tf_xyyaw(self.tf_buffer.lookup_transform('odom', 'base_link', stamp))
            if self.map_odom is None or not self.online:      # chưa chạy: luôn bắt đầu lại từ AMCL
                guess = tf_xyyaw(self.tf_buffer.lookup_transform('map', 'base_link', stamp))
            else:
                guess = compose(self.map_odom, odom)
        except TransformException:
            return
        self.pending = None
        fix = self.walls.refine(guess, x, y)
        if fix is not None and self.online and (
                math.hypot(fix[0] - guess[0], fix[1] - guess[1]) > MAX_FIX
                or abs(wrap(fix[2] - guess[2])) > MAX_FIX_YAW):
            fix = None
        self.match = self.walls.score(fix or guess, x, y)
        self.match_bad = self.match_bad + 1 if fix is None or self.match < MATCH_HOLD else 0
        if fix is not None:
            if self.online:                 # lọc nhẹ để pose không giật theo từng lần quét
                fix = (guess[0] + 0.5 * (fix[0] - guess[0]), guess[1] + 0.5 * (fix[1] - guess[1]),
                       guess[2] + 0.5 * wrap(fix[2] - guess[2]))
            self.map_odom = compose(fix, inverse(odom))

    # ---------------------------------------------------------- điều khiển
    def _hold_reason(self):
        now = self._now()
        if now - self.pose_seen > POSE_TIMEOUT:
            return 'mất định vị'
        if now - self.scan_seen > SCAN_TIMEOUT:
            return 'mất LiDAR'
        if self.match_bad >= MATCH_BAD_COUNT:
            return 'LiDAR không khớp bản đồ'
        if self.disagree_since is not None and now - self.disagree_since > 1.0:
            return 'vị trí LiDAR và AMCL trái nhau'
        x0, y0 = self.node_xy(self.gx, self.gy)
        if self.cur == 'F':
            dx, dy = DIR[self.h]
            x1, y1 = self.node_xy(self.gx + dx, self.gy + dy)
            ex, ey = self.px - x0, self.py - y0
            along, lat = ex * dx + ey * dy, -ex * dy + ey * dx
            if abs(lat) > LANE_TOL or not -NODE_TOL < along < abs(x1 - x0) + abs(y1 - y0) + LANE_TOL:
                return 'lệch khỏi làn'
            if abs(wrap(HEADING_YAW[self.h] - self.yaw)) > LANE_YAW_TOL:
                return 'lệch hướng'
            if now - self.obstacle_seen < CLEAR_TIME:
                return 'vật cản phía trước'
        elif math.hypot(self.px - x0, self.py - y0) > NODE_TOL:
            return 'lệch khỏi ô'
        return None

    def _loop(self):
        self._update_pose()
        self._match_scan()
        if not self.online:
            if self.home:
                self._home_step()
            else:
                self._publish(0.0, 0.0, 0.0)
            return
        if self.cur is None and self.queue and not self.braked:
            self._start_next()
        reason = self._hold_reason() if self.cur else None
        if reason != self.reason:
            self.reason = reason
            self._emit(f'HOLD,{reason}' if reason else 'RESUME')
            at = f' [lệnh {self.cur}, nút ({self.gx},{self.gy},{self.h}), đo được ({self.px:.2f}, {self.py:.2f}, {math.degrees(self.yaw):.0f}°)]'
            self.get_logger().warn(f'{self.robot_ns} DỪNG CHỜ: {reason}{at}' if reason else f'{self.robot_ns} chạy tiếp')
        if reason:
            self.v, self._settle = 0.0, 0
            self._publish(0.0, 0.0, 0.0)
            return
        super()._loop()

    # ------------------------------------------------------- về ô xuất phát
    def _on_cmd(self, msg):
        text = msg.data.strip()
        if text == 'KEEP':
            self.keep_seen = self._now()
        elif text.startswith('GOTO,'):
            try:
                head, *pts = text[5:].split(';')
                job, yaw = head.split(',')
                pts = [tuple(float(v) for v in p.split(',')) for p in pts]
                if len(pts) < 2 or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in pts):
                    raise ValueError
                yaw = None if yaw == '-' else float(yaw)
            except ValueError:
                self.get_logger().warn(f'GOTO sai định dạng: {text}')
                return
            if self.online or self._not_located():
                self._emit(f'HOMEFAIL,{job},robot chưa sẵn sàng')
                return
            self.home = {'job': job, 'pts': deque(pts[1:]), 'from': pts[0], 'yaw': yaw, 'turn': True, 'held': 0.0}
            self.v, self.keep_seen = 0.0, self._now()
        else:
            if text.upper() == 'CLEAR':
                self.home = None
            super()._on_cmd(msg)

    def _home_end(self, event):
        job, self.home, self.reason = self.home['job'], None, None
        self.v = 0.0
        self._publish(0.0, 0.0, 0.0)
        self._emit(event.replace('#', job, 1))
        self._heartbeat()                 # đã đúng ô thì ONLINE ngay

    def _home_step(self):
        now, h = self._now(), self.home
        if now - self.keep_seen > KEEP_TIMEOUT:
            self._home_end('HOMEFAIL,#,mất liên lạc FMS')
            return
        v = w = along = 0.0
        reason = None
        if now - self.pose_seen > POSE_TIMEOUT:
            reason = 'mất định vị'
        elif now - self.scan_seen > SCAN_TIMEOUT:
            reason = 'mất LiDAR'
        elif self.match_bad >= MATCH_BAD_COUNT:
            reason = 'LiDAR không khớp bản đồ'
        elif self.disagree_since is not None and now - self.disagree_since > 1.0:
            reason = 'vị trí không ổn định'
        elif h['pts']:
            (x0, y0), (x1, y1) = h['from'], h['pts'][0]
            length = math.hypot(x1 - x0, y1 - y0)
            line = math.atan2(y1 - y0, x1 - x0)
            c, s = math.cos(line), math.sin(line)
            along = length - (c * (self.px - x0) + s * (self.py - y0))      # còn lại trên đoạn này
            lat = -s * (self.px - x0) + c * (self.py - y0)
            last = len(h['pts']) == 1
            err = wrap(line - self.yaw)
            if along < self.POS_TOL or length < 0.05:
                h['from'], h['turn'] = h['pts'].popleft(), True
                self.v = 0.0
            elif abs(lat) > LANE_TOL + 0.05 or along > length + 0.25:
                self._home_end('HOMEFAIL,#,lệch khỏi đường')
                return
            elif h['turn'] or abs(err) > 0.5:
                h['turn'] = abs(err) > 0.06
                self.v, w = 0.0, self._spin(err)
            elif now - self.obstacle_seen < CLEAR_TIME and not (last and along < 0.05):
                reason = 'vật cản phía trước'
            else:
                self.v = min(self.vmax, self.v + self.acc / self.RATE_HZ, max(0.03, math.sqrt(2 * self.acc * along)))
                v, w = self.v, max(-self.wmax, min(self.wmax, 2.5 * err - 3.0 * lat))
        else:
            err = 0.0 if h['yaw'] is None else wrap(h['yaw'] - self.yaw)
            if abs(err) < self.YAW_TOL:
                self._home_end('HOMED,#')
                return
            w = self._spin(err)
        if self.braked:
            reason = None
            self.v = v = w = 0.0
        if reason:
            self.v = v = w = 0.0
            h['held'] += 1 / self.RATE_HZ
            if h['held'] > HOME_HOLD_LIMIT:
                self._home_end(f'HOMEFAIL,#,{reason}')
                return
        else:
            h['held'] = 0.0
        if reason != self.reason:
            self.reason = reason
            self._emit(f'HOLD,{reason}' if reason else 'RESUME')
        self._publish(v, w, 0.0)

    def _spin(self, err):
        w = max(-self.wmax, min(self.wmax, 2.5 * err))
        return w if abs(w) >= 0.15 else math.copysign(0.15, err)

    def _publish(self, v, w, dt):
        if v == 0.0 and w == 0.0:
            # Đứng yên: gửi 0 thêm 1 s rồi im lặng (đế Create 3 tự dừng khi hết cmd_vel),
            # nhờ vậy vẫn lái tay được bằng teleop. Khi phanh thì gửi 0 liên tục.
            self.w = 0.0
            if self.zeros <= 0 and not self.braked:
                return
            self.zeros -= 1
        else:
            self.zeros = int(self.RATE_HZ)
            if abs(w) > abs(self.w):      # tăng tốc quay từ từ để bớt trượt
                step = self.wacc / self.RATE_HZ
                w = max(self.w - step, min(self.w + step, w))
            self.w = w
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.twist.linear.x, t.twist.angular.z = float(v), float(w)
        self.pub_cmd.publish(t)


def main():
    rclpy.init()
    node = RealAgvController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
