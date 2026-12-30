"""Ros2Gateway — cổng giao tiếp FMS <-> robot ROS 2 (Gazebo hoặc robot thật).

Kế thừa comms.virtual_gateway.VirtualGateway của HETHONG nên FleetManager,
CA*, PSO và tầng phanh runtime (RuntimeBrakeMixin) chạy NGUYÊN BẢN, không sửa.
Điểm khác duy nhất: thay VirtualRobotSim bằng RobotLink — mỗi link nói chuyện
với node agv_controller của 1 robot qua topic ROS 2:

    FMS --(F/L/R, !B/!K, POS)--> /<ns>/fms/cmd   --> agv_controller --> cmd_vel --> Gazebo
    FMS <--(ONLINE, DONE, POSACK)-- /<ns>/fms/event <-- agv_controller <-- odom  <-- Gazebo
    FMS <-------------------------- /<ns>/odom  (pose thật, dùng cho phanh & dashboard)

RobotLink giữ cùng "hợp đồng" với VirtualRobotSim (accept_batch, tick, visual_pose,
emergency_locked, x/y/heading) nên mọi logic chờ ô/claim ô của gateway giữ nguyên.
"""
import json
import math
from collections import deque

from std_msgs.msg import String
from nav_msgs.msg import Odometry

from comms.virtual_gateway import VirtualGateway
from config.settings import LOGIC_INTERVAL_MS

from fms_digital_twin.twin_config import DIR, LEFT, RIGHT, yaw_to_compass_deg

LOOKAHEAD = 2   # số lệnh tối đa đã gửi xuống robot mà chưa có DONE


class RobotLink:
    def __init__(self, node, name, ns, x, y, heading, cell_m, blocked_ticks, axes):
        self.node = node
        self.name = name
        self.ns = ns
        self.x, self.y, self.heading = x, y, heading       # vị trí logic đã xác nhận
        self.cell_m, self.axes = cell_m, axes
        self.blocked_ticks = blocked_ticks
        self.emergency_locked = False
        self.online = False
        self._announced = False
        self.pending_commands = deque()
        self.inflight = deque()          # lệnh đã gửi, chờ DONE
        self.claims = deque()            # ô đã giành trước cho lệnh F đang bay
        self._events = deque()
        self._blocked = 0
        self._busy = False
        self.last_seen = 0.0
        self.odom = None                 # (x_m, y_m, yaw)
        self.located = False             # robot thật: đã biết vị trí nhưng chưa ở ô xuất phát
        self.note, self.match = '', None
        self.loc_note, self.loc_match = '', None      # của localizer
        self.hold = ''                   # lý do robot tự dừng chờ
        self.blocked_by = None           # (robot, ô) đang giữ đường
        self.current_cmd = None
        self.pub = node.create_publisher(String, f'/{ns}/fms/cmd', 50)
        node.create_subscription(String, f'/{ns}/fms/event', self._on_event, 50)
        node.create_subscription(Odometry, f'/{ns}/odom', self._on_odom, 10)
        node.create_subscription(String, f'/{ns}/loc', self._on_loc, 5)

    # ---------------------------------------------------------- ROS callbacks
    def _on_event(self, msg):
        self.last_seen = self.node.get_clock().now().nanoseconds * 1e-9
        text = msg.data.strip()
        kind, _, rest = text.partition(',')
        if kind == 'LOC':                # đã biết vị trí, đang ở ngoài ô xuất phát
            self.located, self.note, self.match = True, '', float(rest)
        elif kind == 'WAIT':
            self.located, self.note, self.match = False, rest, None
        else:
            if kind == 'ONLINE':
                self.located, self.note = True, ''
            self._events.append(text)

    def _on_loc(self, msg):
        d = json.loads(msg.data)
        self.loc_note, self.loc_match = d['note'], d.get('match')

    def _on_odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (p.position.x, p.position.y, yaw)

    def send(self, text):
        self.pub.publish(String(data=text))

    # ------------------------------------------------- hợp đồng VirtualRobotSim
    def accept_batch(self, commands):
        self.pending_commands.extend(commands)
        self._busy = True

    def visual_pose(self):
        """(x, y, góc la bàn độ) từ pose thật của robot; x, y là mét / cell_m (lưới đều thì bằng toạ độ ô)."""
        if self.odom is None:
            return self.axes[0][self.x] / self.cell_m, self.axes[1][self.y] / self.cell_m, {'N': 0.0, 'E': 90.0, 'S': 180.0, 'W': 270.0}[self.heading]
        ox, oy, yaw = self.odom
        return ox / self.cell_m, oy / self.cell_m, yaw_to_compass_deg(yaw)

    def planned_pose(self):
        x, y, h = self.x, self.y, self.heading
        for c in self.inflight:
            if c == 'F':
                dx, dy = DIR[h]
                x, y = x + dx, y + dy
            else:
                h = LEFT[h] if c == 'L' else RIGHT[h]
        return x, y, h

    def tick(self, is_cell_free):
        events = []
        while self._events:
            ev = self._events.popleft()
            parts = ev.split(',')
            kind = parts[0]
            if kind == 'ONLINE':
                self.online = True
            elif kind == 'DONE' and self.inflight:
                cmd = self.inflight.popleft()
                if cmd == 'F':
                    dx, dy = DIR[self.heading]
                    self.x, self.y = self.x + dx, self.y + dy
                    if self.claims:
                        self.claims.popleft()
                    events.append(('STEP', self.heading, 1))
                else:
                    self.heading = LEFT[self.heading] if cmd == 'L' else RIGHT[self.heading]
                    events.append(('TURN', cmd))
            elif kind == 'POSACK':
                self.online = True
            elif kind in ('HOMED', 'HOMEFAIL'):   # kết quả chuyến về ô xuất phát
                events.append(tuple(parts))
            elif kind in ('HOLD', 'RESUME'):      # robot thật tự dừng chờ / chạy tiếp
                self.hold = parts[1] if kind == 'HOLD' else ''
                events.append(tuple(parts))
        if self.online and not self._announced:
            self._announced = True
            events.insert(0, ('ONLINE',))
        if not self.online:
            return events

        # Gửi tiếp lệnh (tối đa LOOKAHEAD lệnh đang bay); mỗi lệnh F phải
        # giành được ô đích trước khi gửi — y hệt luật chờ ô của VirtualGateway.
        self.blocked_by = None
        while not self.emergency_locked and self.pending_commands and len(self.inflight) < LOOKAHEAD:
            cmd = self.pending_commands[0]
            if cmd == 'F':
                px, py, ph = self.planned_pose()
                dx, dy = DIR[ph]
                target = (px + dx, py + dy)
                if not is_cell_free(*target):
                    if not self.inflight:
                        self._blocked += 1
                        if self._blocked >= self.blocked_ticks:
                            # Chờ quá lâu: huỷ phần còn lại để FMS lập lại kế hoạch
                            self.pending_commands.clear()
                            self._blocked = 0
                    break
                self._blocked = 0
                self.claims.append(target)
            self.pending_commands.popleft()
            self.inflight.append(cmd)
            self.send(cmd)
        self.current_cmd = self.inflight[0] if self.inflight else None
        if self._busy and not self.inflight and not self.pending_commands:
            self._busy = False
            events.append(('BATCH_DONE',))
        return events

    def has_work(self):
        return bool(self.inflight or self.pending_commands)

    def occupied_cells(self):
        return {(self.x, self.y), *self.claims}


class Ros2Gateway(VirtualGateway):
    """Gateway ROS 2 dùng chung luồng logic với VirtualGateway của HETHONG."""

    def __init__(self, node, robot_specs, cell_m, simulation_settings, axes):
        super().__init__(simulation_settings)
        self.node = node
        self.robot_specs = {r['name']: r for r in robot_specs}
        self.cell_m, self.axes = cell_m, axes
        self.spatial_braking = True
        self.on_home_event = None        # (tên, 'HOMED' | 'HOMEFAIL', số việc, lý do)

    def set_robots(self, robots_dict):
        self.robots = robots_dict
        blocked = self.simulation_settings.ticks(self.simulation_settings.blocked_timeout_s, LOGIC_INTERVAL_MS)
        if not self._sims:
            for name, r in robots_dict.items():
                spec = self.robot_specs[name]
                self._sims[name] = RobotLink(self.node, name, spec['ns'], r.x, r.y, r.heading,
                                             self.cell_m, blocked, self.axes)
        self.dispatcher.reset()
        self._motion_targets.clear()
        self._braked.clear()
        self._braked_ticks.clear()

    def connect(self, port=None, baudrate=None):
        self.connected = True
        self._log('>>> CONNECTED to ROS 2 GATEWAY (Gazebo digital twin)')
        return True

    # Pose thật (cm) cho tầng phanh runtime
    def _pos_cm(self, robot):
        link = self._sims.get(robot.name)
        x, y = (link.visual_pose()[:2] if link is not None else (robot.x, robot.y))
        return x * self.simulation_settings.cell_cm, y * self.simulation_settings.cell_cm

    def send_raw_line(self, cmd):
        if not cmd or not self.connected:
            return
        self._log(f'>>> {cmd}')
        parts = cmd.split()
        if len(parts) == 2 and parts[0] in self._sims:
            link = self._sims[parts[0]]
            if parts[1] == '!B':
                link.emergency_locked = True
            elif parts[1] == '!K':
                link.emergency_locked = False
            link.send(parts[1])
            self._track_brake_command(cmd)

    def set_pose(self, target, x, y, heading):
        link = self._sims.get(target)
        if link is not None:
            link.x, link.y, link.heading = x, y, heading
            link.send(f'POS,{x},{y},{heading}')
        super().set_pose(target, x, y, heading)

    def tick(self, now_tick):
        if not self.connected or not self.robots:
            return

        def is_cell_free(x, y, me):
            for other, link in self._sims.items():
                if other != me and (x, y) in link.occupied_cells():
                    self._sims[me].blocked_by = (other, (x, y))
                    key = (me, x, y)
                    if key not in self._audit_logged:
                        self._audit_logged.add(key)
                        self._log(f'[CHỜ ĐƯỜNG] {me} chờ ô ({x},{y}) do {other} đang giữ.')
                    self.audit_block_count += 1
                    return False
            return True

        for name, link in self._sims.items():
            events = link.tick(lambda x, y, n=name: is_cell_free(x, y, n))
            r = self.robots.get(name)
            # Robot thật/Gazebo chạy theo thời gian thực: còn việc thì giữ watchdog bận.
            if r is not None and link.has_work():
                r.hardware_busy_timeout = max(getattr(r, 'hardware_busy_timeout', 0), 200)
            rid = name.replace('ESP', '')
            for ev in events:
                kind = ev[0]
                if kind == 'ONLINE':
                    self._log(f'@{rid},ONLINE')
                    if r is not None and not r.alive:
                        r.alive = True
                        if self._on_robot_online:
                            self._on_robot_online(name)
                elif kind == 'HOLD':
                    self._log(f'[DỪNG CHỜ] {name}: {ev[1]}')
                elif kind == 'RESUME':
                    self._log(f'[CHẠY TIẾP] {name}')
                elif kind in ('HOMED', 'HOMEFAIL') and self.on_home_event:
                    self.on_home_event(name, kind, int(ev[1]), ev[2] if len(ev) > 2 else '')
                elif kind == 'STEP':
                    _, heading, count = ev
                    self._log(f'@{rid},STEP,{heading},{count}')
                    if self._on_step:
                        self._on_step(name, heading, count)
                    self._maybe_scan_rfid(name, link)
                elif kind == 'TURN':
                    self._log(f'@{rid},TURN,{ev[1]}')
                    if r is not None:
                        r.heading = link.heading
                    if self._on_turn:
                        self._on_turn(name, ev[1])
                elif kind == 'BATCH_DONE':
                    self._log(f'@{rid},BATCH_DONE')
                    if r is not None:
                        r.wait_robot = False
                    if self._on_batch_done:
                        self._on_batch_done(name)
                    self._maybe_scan_rfid(name, link)
        self.pump_queues()
