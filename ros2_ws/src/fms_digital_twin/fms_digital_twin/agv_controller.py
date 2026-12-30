"""AGV Controller — "firmware số" chạy trên mỗi robot (tương đương NMTDH_x.ino).

Nhận lệnh lưới từ FMS qua topic  <ns>/fms/cmd   (std_msgs/String):
    'F' | 'L' | 'R'      : tiến 1 ô / quay trái 90° / quay phải 90° (xếp hàng đợi)
    'FFLF'               : nhiều lệnh một lần (giống gói batch ESP-NOW)
    '!B' / '!K'          : phanh khẩn cấp / nhả phanh
    'POS,x,y,h'          : đặt lại vị trí logic (Set Map)
    'CLEAR'              : huỷ hàng đợi lệnh
Phản hồi qua  <ns>/fms/event  (std_msgs/String):
    'ONLINE' | 'DONE,<cmd>,<gx>,<gy>,<h>' | 'POSACK,x,y,h'

Chế độ:
    mode=gazebo    : đọc <ns>/odom (pose thật trong Gazebo), xuất <ns>/cmd_vel
    mode=kinematic : tự tích phân mô hình vi sai lý tưởng, tự xuất <ns>/odom
                     (chạy được khi máy chưa cài Gazebo)
    mode=real      : TurtleBot 4 thật, xem agv_real.py
"""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from fms_digital_twin.twin_config import DIR, LEFT, RIGHT, HEADING_YAW, wrap


class AgvController(Node):
    RATE_HZ = 50.0
    POS_TOL = 0.004     # m, sai số cho phép khi dừng ở tâm ô
    YAW_TOL = 0.02      # rad

    def __init__(self):
        super().__init__('agv_controller')
        p = self.declare_parameter
        self.cell = p('cell_m', 0.5).value
        self.gx = int(p('start_x', 0).value)
        self.gy = int(p('start_y', 0).value)
        # Hướng truyền dạng số 0..3 = N,E,S,W (chuỗi 'N' bị YAML hiểu thành False)
        self.h = 'NESW'[int(p('start_heading', 0).value) % 4]
        self.vmax = p('linear_speed', 0.25).value          # m/s (TurtleBot4 ~0.31 max)
        self.acc = p('linear_accel', 0.5).value            # m/s^2
        self.wmax = p('angular_speed', math.radians(90)).value  # rad/s
        self.mode = p('mode', 'gazebo').value

        # Vị trí từng cột/hàng (m); lưới đều thì để trống
        self.col_x, self.row_y = list(p('col_x', [0.0]).value), list(p('row_y', [0.0]).value)

        self.queue = deque()
        self.cur = None
        self.braked = False
        self.online = False
        self.v = 0.0
        self.w = 0.0
        self._settle = 0
        self._line_origin = None
        # Pose thực (m, rad)
        self.px, self.py = self.node_xy(self.gx, self.gy)
        self.yaw = HEADING_YAW[self.h]
        self.have_pose = self.mode == 'kinematic'

        self.pub_ev = self.create_publisher(String, 'fms/event', 20)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(String, 'fms/cmd', self._on_cmd, 50)
        if self.mode != 'gazebo':
            self.pub_odom = self.create_publisher(Odometry, 'odom', 10)
        else:
            self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_timer(1.0 / self.RATE_HZ, self._loop)
        self.create_timer(1.0, self._heartbeat)
        self.get_logger().info(
            f'AGV controller [{self.get_namespace()}] mode={self.mode} start=({self.gx},{self.gy},{self.h})')

    def node_xy(self, gx, gy):
        """Tâm nút lưới (m)."""
        if len(self.col_x) < 2:
            return gx * self.cell, gy * self.cell
        return (self.col_x[max(0, min(gx, len(self.col_x) - 1))], self.row_y[max(0, min(gy, len(self.row_y) - 1))])

    # ------------------------------------------------------------------ I/O
    def _emit(self, text):
        self.pub_ev.publish(String(data=text))

    def _heartbeat(self):
        if self.have_pose and not self.online:
            self.online = True
        if self.online:
            self._emit('ONLINE')   # FMS dùng như watchdog/heartbeat

    def _on_odom(self, msg):
        self.px = msg.pose.pose.position.x
        self.py = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.have_pose = True

    def _on_cmd(self, msg):
        text = msg.data.strip().upper()
        if not text:
            return
        if text == '!B':
            self.braked = True
        elif text == '!K':
            self.braked = False
        elif text == 'CLEAR':
            self.queue.clear()
            self.cur = None
        elif text.startswith('POS,'):
            try:
                _, x, y, h = text.split(',')
                self.gx, self.gy, self.h = int(x), int(y), h
                self.queue.clear()
                self.cur = None
                if self.mode == 'kinematic':
                    (self.px, self.py), self.yaw = self.node_xy(self.gx, self.gy), HEADING_YAW[h]
                self._emit(f'POSACK,{self.gx},{self.gy},{self.h}')
            except (ValueError, KeyError):
                self.get_logger().warn(f'POS sai định dạng: {text}')
        elif all(c in 'FLR' for c in text):
            self.queue.extend(text)
        else:
            self.get_logger().warn(f'Lệnh không hỗ trợ: {text}')

    # ------------------------------------------------------------ điều khiển
    def _start_next(self):
        self.cur = self.queue.popleft() if self.queue else None
        self._settle = 0
        if self.cur == 'F':
            # Đường thẳng tham chiếu: đi qua tâm ô hiện tại theo hướng h
            self._line_origin = self.node_xy(self.gx, self.gy)

    def _chained_forward(self):
        n = 0
        for c in self.queue:
            if c != 'F':
                break
            n += 1
        return n

    def _loop(self):
        dt = 1.0 / self.RATE_HZ
        v_cmd, w_cmd = 0.0, 0.0
        if self.have_pose and not self.braked:
            if self.cur is None and self.queue:
                self._start_next()
            if self.cur == 'F':
                v_cmd, w_cmd = self._forward(dt)
            elif self.cur in ('L', 'R'):
                w_cmd = self._turn(dt)
        if self.braked:
            self.v = 0.0
        self._publish(v_cmd, w_cmd, dt)

    def _forward(self, dt):
        dx, dy = DIR[self.h]
        tx, ty = self.node_xy(self.gx + dx, self.gy + dy)
        along = (tx - self.px) * dx + (ty - self.py) * dy          # còn bao xa tới tâm ô đích
        ox, oy = self._line_origin
        lat = (self.px - ox) * (-dy) + (self.py - oy) * dx          # lệch trái(+)/phải(-) so với vạch
        chained = self._chained_forward()
        ex, ey = self.node_xy(self.gx + dx * (1 + chained), self.gy + dy * (1 + chained))
        remaining = along + abs(ex - tx) + abs(ey - ty)
        if along <= (max(0.02, self.POS_TOL) if chained else self.POS_TOL):
            self.gx += dx
            self.gy += dy
            self._emit(f'DONE,F,{self.gx},{self.gy},{self.h}')
            if chained:
                self._start_next()        # nối tiếp không giảm tốc (giống firmware chạy dải F)
            else:
                self.cur = None
                self.v = 0.0
                return 0.0, 0.0
        v_target = min(self.vmax, math.sqrt(2 * self.acc * max(remaining, 0.0)))
        v_target = max(v_target, 0.03)
        self.v = min(v_target, self.v + self.acc * dt) if v_target > self.v else v_target
        yaw_err = wrap(HEADING_YAW[self.h] - self.yaw)
        w = 3.0 * yaw_err - 4.0 * lat
        return self.v, max(-self.wmax, min(self.wmax, w))

    def _turn(self, dt):
        new_h = LEFT[self.h] if self.cur == 'L' else RIGHT[self.h]
        err = wrap(HEADING_YAW[new_h] - self.yaw)
        if abs(err) < self.YAW_TOL:
            self._settle += 1
            if self._settle >= 3:
                self.h = new_h
                self._emit(f'DONE,{self.cur},{self.gx},{self.gy},{self.h}')
                self.cur = None
                return 0.0
            return 0.0
        self._settle = 0
        w = max(-self.wmax, min(self.wmax, 3.0 * err))
        if abs(w) < 0.15:
            w = math.copysign(0.15, err)
        return w

    def _publish(self, v, w, dt):
        t = Twist()
        t.linear.x = float(v)
        t.angular.z = float(w)
        if self.mode == 'kinematic':
            self.px += v * math.cos(self.yaw) * dt
            self.py += v * math.sin(self.yaw) * dt
            self.yaw = wrap(self.yaw + w * dt)
            self._publish_odom(v, w)
        else:
            self.pub_cmd.publish(t)

    def _publish_odom(self, v, w):
        o = Odometry()
        o.header.stamp = self.get_clock().now().to_msg()
        o.header.frame_id = 'world'
        o.child_frame_id = f'{self.get_namespace().strip("/")}/base_link'
        o.pose.pose.position.x = self.px
        o.pose.pose.position.y = self.py
        o.pose.pose.orientation.z = math.sin(self.yaw / 2)
        o.pose.pose.orientation.w = math.cos(self.yaw / 2)
        o.twist.twist.linear.x = float(v)
        o.twist.twist.angular.z = float(w)
        self.pub_odom.publish(o)


def main():
    rclpy.init()
    node = AgvController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
