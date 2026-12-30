"""FMS Server — chạy lõi điều phối HETHONG (FleetManager + CA* + PSO + phanh runtime)
trên ROS 2, điều khiển đội robot trong Gazebo, và phục vụ web dashboard giám sát.

    ros2 run fms_digital_twin fms_server --ros-args -p map:=Macdinh.json -p robot_count:=5

Dashboard: http://localhost:8080  (tham số http_port)
Topic xuất bản thêm: /fms/state (std_msgs/String, JSON 5 Hz) cho các module mở rộng.
"""
import itertools
import json
import math
import os
import queue
import threading
import time
from collections import deque
from dataclasses import replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

from fms_digital_twin import twin_config as tc
from fms_digital_twin.homing import ROBOT_HARD, Homing, Planner
from fms_digital_twin.scan_match import WallMap, compose, inverse
from fms_digital_twin.session_log import SessionLog, new_session

LOC_NOTES = {                      # ghi chú của localizer (không dấu cho RViz) -> dashboard
    'cho du lieu': 'chờ dữ liệu', 'khong co scan': 'không có LiDAR (bridge tắt hoặc đang trên dock)',
    'khong co odom': 'không có odom', 'dang tim vi tri': 'đang tìm vị trí',
    'mo ho: can 2D Pose Estimate': 'không chắc vị trí, hãy bấm Đặt vị trí',
    'LiDAR khong khop ban do': 'LiDAR không khớp bản đồ', 'mat dau, dang tim lai': 'mất dấu, đang tìm lại',
    '2D Pose Estimate khong khop, chon lai': 'vị trí vừa đặt không khớp LiDAR, đặt lại'}


class HomeRobot:
    """Robot nhìn từ phía Homing: đổi giữa hệ lưới của FMS và hệ bản đồ quét."""

    def __init__(self, link, frame):
        self.link, self.frame = link, frame

    online = property(lambda self: self.link.online)
    located = property(lambda self: self.link.located)

    @property
    def note(self):
        k = self.link.loc_note
        return LOC_NOTES.get(k, k) or self.link.note

    def pose(self):
        return compose(self.frame, self.link.odom) if self.link.odom else None

    def status_age(self):
        return self.link.node.get_clock().now().nanoseconds * 1e-9 - self.link.last_seen

    def go(self, job, path, yaw):
        back = inverse(self.frame)
        pts = [compose(back, (*p, 0.0))[:2] for p in path]
        head = '-' if yaw is None else f'{compose(back, (0.0, 0.0, yaw))[2]:.4f}'
        self.link.send(f'GOTO,{job},{head};' + ';'.join(f'{x:.3f},{y:.3f}' for x, y in pts))

    def stop(self):
        self.link.send('CLEAR')

    def keepalive(self):
        self.link.send('KEEP')


class FmsServer(Node):
    def __init__(self):
        super().__init__('fms_server')
        p = self.declare_parameter
        hethong = tc.find_hethong(p('hethong_path', '').value or None)
        map_path = tc.resolve_map(hethong, p('map', 'Macdinh.json').value)
        self.cell_m = float(p('cell_m', 0.5).value)
        count = int(p('robot_count', 5).value)
        algo = p('algorithm', 'ca_pso').value
        ns_map = json.loads(p('ns_map', '{}').value)     # sim:=real: {"ESP01": "robot1"}
        port = int(p('http_port', 8080).value)
        self.autostart = bool(p('autostart', False).value)
        lin = float(p('linear_speed', 0.25).value)
        acc = float(p('linear_accel', 0.5).value)
        ang = float(p('angular_speed', math.radians(90)).value)

        # ---- 1) Nạp HETHONG + bản đồ TRƯỚC khi import các module đọc hằng số bản đồ
        tc.import_hethong(hethong)
        from config import settings
        self.map_data = tc.load_map(map_path)
        if not settings.load_custom_map(map_data=self.map_data):
            raise RuntimeError(f'HETHONG không nạp được bản đồ {map_path}')
        self.settings = settings
        self.axes = tc.load_axes(map_path, self.map_data, self.cell_m)
        real = tc.load_real(map_path, hethong) if map_path.with_suffix('.real.yaml').is_file() else {}
        from config.simulation import load_settings
        from config.algorithm import make_algorithm, ALGORITHMS
        from algorithms.traffic import TrafficManager
        from core.fleet_manager import FleetManager
        from core.robot_proxy import SimulationProxy
        from core.robot_state import RobotState
        from core.brake_state import is_robot_braked
        from fms_digital_twin.ros2_gateway import Ros2Gateway
        self._is_braked = is_robot_braked
        if algo not in ALGORITHMS:
            self.get_logger().warn(f'Thuật toán {algo} không có, dùng ca_pso')
            algo = 'ca_pso'
        self.algorithm_label = ALGORITHMS[algo]

        # ---- 2) Thông số vật lý: giữ tỉ lệ phanh của HETHONG theo kích thước ô mới
        base = load_settings()
        scale = self.cell_m * 100.0 / base.cell_cm
        self.params = replace(
            base, cell_cm=self.cell_m * 100.0,
            vehicle_width_cm=34.2, vehicle_length_cm=34.2, localization_from_rear_cm=17.1,
            speed_cm_s=lin * 100.0, acceleration_cm_s2=acc * 100.0, turn_deg_s=math.degrees(ang),
            brake_stop_cm=base.brake_stop_cm * scale, brake_release_cm=base.brake_release_cm * scale,
            recall_radius_cm=base.recall_radius_cm * scale, blocked_timeout_s=max(base.blocked_timeout_s, 4.0))
        if 'brake_stop_m' in real:
            self.params = replace(self.params, brake_stop_cm=real['brake_stop_m'] * 100.0,
                                  brake_release_cm=real['brake_release_m'] * 100.0)
        self.tick_ms = settings.LOGIC_INTERVAL_MS

        # ---- 3) Lõi điều phối của HETHONG
        self.robot_specs = tc.robot_list(self.map_data, count, ns_map)
        traffic = TrafficManager(settings.GRID_N, settings.REMOVE_NODES)
        planner, allocator = make_algorithm(algo, settings.GRID_N, traffic)
        gaps = [b - a for axis in self.axes for a, b in zip(axis, axis[1:])]
        typical = replace(self.params, cell_cm=100.0 * sum(gaps) / len(gaps))      # lưới không đều: lấy trung bình
        planner.action_ticks = max(typical.command_ticks('F', self.tick_ms),
                                   self.params.command_ticks('L', self.tick_ms))
        proxy = SimulationProxy()
        self.fleet = fleet = FleetManager(settings.GRID_N, traffic, planner, proxy, sub=settings.SUB,
                                          algorithm_mode=algo, allocator_class=allocator,
                                          simulation_settings=self.params)
        fleet.hardware_mode = True
        for spec in self.robot_specs:
            r = RobotState(spec['name'], spec['color'], sub=settings.SUB)
            r.x, r.y, r.heading = spec['x'], spec['y'], spec['heading']
            r.visual_heading = r.heading
            r.sync_sub_from_grid()
            r.alive = False            # chỉ "sống" khi robot Gazebo báo ONLINE
            fleet.robots[spec['name']] = r
            planner.reservations[r.x, r.y, 0] = spec['name']

        self.travel = {s['name']: 0.0 for s in self.robot_specs}      # m
        self.logs = deque(maxlen=600)
        self._log_seq = 0
        folder = Path(os.environ['FMS_SESSION_DIR']) if os.environ.get('FMS_SESSION_DIR') else new_session(hethong)
        names = {tuple(c): n for n, c in real.get('stations', {}).items()}
        w, h = tc.grid_size(self.map_data)
        self.session = SessionLog(folder, {
            'Bản đồ': map_path.name, 'Robot': ', '.join(f"{s['name']}={s['ns'].split('/')[-1]}" for s in self.robot_specs),
            'Thuật toán': self.algorithm_label, 'Tốc độ': f'{lin:g} m/s'},
            {names.get((x, y), f'({x},{y})'): (self.axes[0][x], self.axes[1][y]) for x in range(w) for y in range(h)
             if (x, y) not in settings.REMOVE_NODES})
        self.gateway = gw = Ros2Gateway(self, self.robot_specs, self.cell_m, self.params, self.axes)
        gw._log = self._log
        gw.coop = planner
        gw.dispatch_allow = self._dispatch_allow
        gw.brake_stop_cm = self.params.brake_stop_cm
        gw.brake_release_cm = self.params.brake_release_cm
        gw.cell_cm = self.params.cell_cm
        gw.set_robots(fleet.robots)
        gw._on_step = self._on_step
        gw._on_turn = lambda name, d: setattr(fleet.robots[name], 'visual_heading', fleet.robots[name].heading)
        gw._on_rfid = fleet.handle_rfid_scan
        gw._on_robot_online = lambda name: self._log(f'[ONLINE] {name} đã kết nối')
        proxy.gateway = gw
        gw.connect()

        # ---- robot thật: tự về ô xuất phát từ chỗ bất kỳ
        self.homing = None
        self.stations = real.get('stations', {})
        self.start_after = False
        self._home_tick = 0
        if ns_map:
            self.frame = (float(real['origin_x']), float(real['origin_y']), float(real['yaw_rad']))
            self.walls = WallMap(real['scan_map'], *self.frame[:2])
            goals = {n: compose(self.frame, (self.axes[0][s['x']], self.axes[1][s['y']], tc.HEADING_YAW[s['heading']]))
                     for n, s in ((s['name'], s) for s in self.robot_specs)}
            near = min((math.dist(a[:2], b[:2]) for a, b in itertools.combinations(goals.values(), 2)), default=9.0)
            self.homing = Homing(Planner(self.walls, min(ROBOT_HARD, near - 0.03)), {n: HomeRobot(gw._sims[n], self.frame) for n in goals},
                                 goals, self._log)
            gw.on_home_event = self.homing.on_event
            self.pub_pose = {s['name']: self.create_publisher(PoseWithCovarianceStamped, f"/{s['ns']}/initialpose", 5)
                             for s in self.robot_specs}

        # ---- 4) Trạng thái chạy + vòng lặp
        self.running_s = 0.0
        self.history = [(0.0, 0)]
        self.estop = False
        self.cmd_q = queue.Queue()
        self._snapshot = '{}'
        self._snap_lock = threading.Lock()
        self.pub_state = self.create_publisher(String, '/fms/state', 10)
        self._last = time.monotonic()
        self.create_timer(self.tick_ms / 1000.0, self._logic_tick)
        self.create_timer(0.2, self._publish_state)
        self.create_timer(1.0, self._record)
        self._static_map = json.dumps(self._build_static_map())
        self._start_http(port)
        self._log(f'[LOG] Ghi phiên này vào {folder}')
        self._log(f'[FMS] Bản đồ {map_path.name}, {len(self.robot_specs)} robot, thuật toán: {self.algorithm_label}')
        self.get_logger().info(f'FMS dashboard: http://localhost:{port}')

    # ---------------------------------------------------------------- logic
    def _log(self, msg):
        self._log_seq += 1
        self.logs.append((self._log_seq, time.strftime('%H:%M:%S'), str(msg)))
        try:
            self.session.event(msg)
        except (OSError, ValueError):      # đầy ổ đĩa hoặc đang tắt: không được ảnh hưởng việc điều phối
            pass

    def _why(self, r, link):
        """Vì sao robot này chưa chạy, theo thứ tự ưu tiên. Rỗng nếu nó đang có lệnh và không bị chặn."""
        if not r.alive:
            return 'chưa online'
        if link.hold:
            return f'tự dừng: {link.hold}'
        if r.name in self.gateway._braked:
            return f"phanh tránh {self.gateway._braked[r.name].get('blocker')}"
        if link.inflight:
            return 'đang làm lệnh ' + link.inflight[0]
        if link.blocked_by:
            other, cell = link.blocked_by
            return f'chờ ô {cell[0]},{cell[1]} do {other} giữ'
        if link.pending_commands or r.path_queue:
            return 'chờ gửi lệnh'
        if r.state == 'IDLE':
            return 'chưa có đơn'
        return f'chờ FMS (lấy/trả hàng hoặc chưa có đường), {r.state}'

    def _record(self):
        f, rows = self.fleet, []
        for spec in self.robot_specs:
            r, link = f.robots[spec['name']], self.gateway._sims[spec['name']]
            if link.odom is None:
                continue
            x, y, yaw = link.odom
            rows.append(dict(name=r.name, x=x, y=y, yaw=math.degrees(yaw), cell=f'{r.x},{r.y}', heading=r.heading, state=r.state,
                             target=f'{r.target_node[0]},{r.target_node[1]}' if r.target_node else '',
                             cmd=''.join([*link.inflight, *link.pending_commands]),
                             match='' if link.loc_match is None else link.loc_match, why=self._why(r, link)))
        try:
            self.session.sample(rows, f.is_running and not f.is_paused and not self.estop, f.rfid_total_delivered, self.running_s)
        except (OSError, ValueError) as e:
            self.get_logger().error(f'không ghi được log phiên: {e}', throttle_duration_sec=30)

    def _dispatch_allow(self, r):
        return (self.fleet.is_running and not self.fleet.is_paused and not self.estop
                and not getattr(r, 'paused', False))

    def _on_step(self, name, heading, count):
        r = self.fleet.robots[name]
        dx, dy = tc.DIR[heading]
        x0, y0 = r.x, r.y
        r.x += dx * count
        r.y += dy * count
        self.travel[name] += abs(self.axes[0][r.x] - self.axes[0][x0]) + abs(self.axes[1][r.y] - self.axes[1][y0])
        r.heading = r.visual_heading = heading
        r.total_distance += count      # số ô đã đi (hardware_mode không tự đếm)
        r.alive = True

    def _handle_command(self, cmd):
        f = self.fleet
        h = self.homing
        if isinstance(cmd, tuple):
            self._set_pose(*cmd)
        elif h and h.active and cmd in ('start', 'home', 'pause'):
            if cmd == 'pause':
                h.cancel('người vận hành huỷ')
        elif cmd in ('start', 'home') and h and not f.is_running and h.away():
            if self.estop:
                self._log('[CẢNH BÁO] Đang dừng khẩn cấp, hãy nhả trước.')
                return
            waiting = h.waiting()
            if waiting:                # xe chưa rõ vị trí có thể nằm ngay trên đường đi
                self._log('[CẢNH BÁO] Chưa cho robot chạy, cần định vị đủ xe: '
                          + '; '.join(f'{n}: {w}' for n, w in waiting.items()))
                return
            self.start_after = cmd == 'start'
            h.start()
            self._log('[VỀ XUẤT PHÁT] Robot tự về ô xuất phát, lần lượt từng xe'
                      + (', xong sẽ bắt đầu điều phối' if self.start_after else ''))
        elif cmd == 'start' and not f.is_running:
            if not any(r.alive for r in f.robots.values()):
                self._log('[CẢNH BÁO] Chưa có robot nào ONLINE — kiểm tra Gazebo/agv_controller.')
                return
            f.is_running, f.is_paused = True, False
            f.start_time = time.time()
            self._log('[FMS] KHỞI ĐỘNG điều phối')
        elif cmd == 'pause' and f.is_running and not f.is_paused:
            f.is_paused = True
            self._log('[FMS] TẠM DỪNG — robot chạy nốt lệnh đã nhận rồi đứng')
        elif cmd == 'resume' and f.is_running and f.is_paused:
            f.is_paused = False
            self._log('[FMS] TIẾP TỤC vận hành')
        elif cmd == 'estop' and not self.estop:
            self.estop = True
            for name in f.robots:
                self.gateway.send_raw_line(f'{name} !B')
            self._log('[FMS] DỪNG KHẨN CẤP — phanh toàn bộ đội xe')
        elif cmd == 'release' and self.estop:
            self.estop = False
            for name in f.robots:
                if name not in self.gateway._braked:
                    self.gateway.send_raw_line(f'{name} !K')
            self._log('[FMS] Nhả dừng khẩn cấp')

    def _set_pose(self, name, x, y, yaw):
        """Người vận hành chỉ vị trí robot trên dashboard (ô lưới, rad) -> localizer khớp LiDAR từ đó."""
        if self.homing is None or self.fleet.is_running or self.homing.active or self.gateway._sims[name].online:
            self._log(f'[CẢNH BÁO] Chỉ đặt vị trí được khi {name} chưa online và đội xe đang đứng yên.')
            return
        X, Y, a = compose(self.frame, (x * self.cell_m, y * self.cell_m, yaw))
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = X, Y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        self.pub_pose[name].publish(m)
        self._log(f'[ĐỊNH VỊ] Đặt vị trí {name} tại ({x:.1f}, {y:.1f})')

    def _logic_tick(self):
        now = time.monotonic()
        dt, self._last = now - self._last, now
        while not self.cmd_q.empty():
            self._handle_command(self.cmd_q.get_nowait())
        f, gw = self.fleet, self.gateway
        try:
            if f.is_running and not f.is_paused and not self.estop:
                self.running_s += dt
                f.update_tick()
                gw.pump_queues()
            if f.is_running and not self.estop:
                gw.check_collisions_and_brake()
            gw.tick(f.tick_counter)
            f.take_delivery_departures()
            self._home_tick += 1
            if self.homing and self._home_tick * self.tick_ms >= 300:
                self._home_tick = 0
                if self.homing.tick() and self.start_after:
                    self._handle_command('start')
        except Exception as e:     # không để 1 lỗi làm sập cả digital twin
            import traceback
            self._log(f'!!! LỖI LOGIC TICK: {e}')
            self.get_logger().error(traceback.format_exc())
        if self.history[-1][0] + 5.0 <= self.running_s:
            self.history.append((round(self.running_s, 1), f.rfid_total_delivered))

    # ------------------------------------------------------------ snapshots
    def _build_static_map(self):
        s = self.settings
        w, h = tc.grid_size(self.map_data)
        deliveries = [[x, y, int(code)] for code, nodes in s.CONFIG_DELIVERY_LOCATIONS.items() for x, y in nodes]
        return {'width': w, 'height': h, 'cell_m': self.cell_m, 'room': self._room(),
                'col': [v / self.cell_m for v in self.axes[0]], 'row': [v / self.cell_m for v in self.axes[1]],
                'stations': self.stations,
                'pickups': [list(p) for p in s.PICKUP_NODES], 'deliveries': deliveries,
                'edges': [[e['from'], e['to']] for e in (s.DIRECTED_EDGES or [])],
                'robots': [{k: r[k] for k in ('name', 'ns', 'color')} for r in self.robot_specs],
                'algorithm': self.algorithm_label}

    def _room(self):
        """Mép tường/vật trên bản đồ quét, đổi sang ô lưới, để dashboard vẽ cả phòng. None nếu mô phỏng."""
        if self.homing is None:
            return None
        w, back = self.walls, inverse(self.frame)
        rows, cols = ((w.d <= 0) & (w.d > -0.08)).nonzero()
        pts = [compose(back, (w.ox + (c + 0.5) * w.res, w.oy + (r + 0.5) * w.res, 0.0)) for r, c in zip(rows, cols)]
        return {'dot': round(w.res / self.cell_m, 3), 'angle': -self.frame[2],
                'walls': [[round(x / self.cell_m, 2), round(y / self.cell_m, 2)] for x, y, _ in pts]}

    def _home_path(self, name):
        h = self.homing
        if not h or h.mover != name:
            return []
        back, me = inverse(self.frame), h.robots[name].pose()
        pts = [compose(back, (*p, 0.0)) for p in h.path[1:]]
        return [[round(x / self.cell_m, 2), round(y / self.cell_m, 2)] for x, y, _ in pts] if me else []

    def _path_cells(self, r):
        x, y, h = r.x, r.y, r.heading
        link = self.gateway._sims.get(r.name)
        cmds = []
        if link is not None:
            cmds += list(link.inflight) + list(link.pending_commands)
        cmds += [c for c in r.path_queue if c in 'FLR']
        cells = []
        for c in cmds[:60]:
            if c == 'F':
                dx, dy = tc.DIR[h]
                x, y = x + dx, y + dy
                cells.append([x, y])
            elif c == 'L':
                h = tc.LEFT[h]
            elif c == 'R':
                h = tc.RIGHT[h]
        return cells

    def _state(self):
        f = self.fleet
        robots = []
        for spec in self.robot_specs:
            r = f.robots[spec['name']]
            link = self.gateway._sims[spec['name']]
            vx, vy, ang = link.visual_pose()
            robots.append({
                'name': r.name, 'ns': spec['ns'], 'color': spec['color'],
                'x': round(vx, 3), 'y': round(vy, 3), 'angle': round(ang, 1),
                'gx': r.x, 'gy': r.y, 'heading': r.heading, 'state': r.state,
                'online': bool(r.alive), 'located': link.located, 'known': link.odom is not None,
                'note': self.homing.robots[r.name].note if self.homing and not link.online and not link.located else '',
                'match': link.match, 'homing': bool(self.homing and self.homing.mover == r.name),
                'start': [spec['x'], spec['y'], spec['heading']], 'home_path': self._home_path(r.name),
                'braked': bool(self._is_braked(r, self.gateway)),
                'target': list(r.target_node) if r.target_node else None,
                'pickup': list(r.current_job_pickup) if r.current_job_pickup else None,
                'address': r.future_delivery_logical_id,
                'delivered': r.delivered_count, 'distance_cells': r.total_distance, 'distance_m': round(self.travel[r.name], 1),
                'wait_ticks': r.total_wait_ticks, 'stuck_events': r.total_stuck_events,
                'path': self._path_cells(r)})
        minutes = self.running_s / 60.0
        return {'real': self.homing is not None, 'homing': bool(self.homing and self.homing.active),
                'start_after': self.start_after, 'running': f.is_running, 'paused': f.is_paused, 'estop': self.estop,
                'tick': f.tick_counter, 'elapsed_s': round(self.running_s, 1),
                'delivered': f.rfid_total_delivered,
                'throughput_per_min': round(f.rfid_total_delivered / minutes, 2) if minutes > 0.05 else 0.0,
                'brake_count': len(self.gateway._braked), 'wait_events': self.gateway.audit_block_count,
                'history': self.history[-240:], 'robots': robots,
                'logs': list(self.logs)[-200:]}

    def _publish_state(self):
        try:
            data = json.dumps(self._state(), ensure_ascii=False)
        except Exception as e:
            self.get_logger().error(f'snapshot lỗi: {e}')
            return
        with self._snap_lock:
            self._snapshot = data
        self.pub_state.publish(String(data=data))

    # ----------------------------------------------------------------- HTTP
    def _start_http(self, port):
        web_dir = Path(get_package_share_directory('fms_digital_twin')) / 'web'
        server = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype):
                data = body.encode('utf-8') if isinstance(body, str) else body
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    self._send(200, (web_dir / 'index.html').read_bytes(), 'text/html; charset=utf-8')
                elif self.path == '/api/map':
                    self._send(200, server._static_map, 'application/json')
                elif self.path == '/api/state':
                    with server._snap_lock:
                        body = server._snapshot
                    self._send(200, body, 'application/json')
                else:
                    self._send(404, 'not found', 'text/plain')

            def do_POST(self):
                if self.path.startswith('/api/cmd/'):
                    cmd = self.path.rsplit('/', 1)[-1]
                    if cmd in ('start', 'home', 'pause', 'resume', 'estop', 'release'):
                        server.cmd_q.put(cmd)
                        self._send(200, '{"ok":true}', 'application/json')
                        return
                elif self.path.startswith('/api/pose/'):
                    name = self.path.rsplit('/', 1)[-1]
                    try:
                        body = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length', 0)), 500)))
                        pose = tuple(float(body[k]) for k in ('x', 'y', 'yaw'))
                        if name in server.fleet.robots and all(map(math.isfinite, pose)):
                            server.cmd_q.put((name, *pose))
                            self._send(200, '{"ok":true}', 'application/json')
                            return
                    except (ValueError, KeyError, TypeError):
                        pass
                self._send(400, '{"ok":false}', 'application/json')

        self.httpd = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        if self.autostart:
            def delayed():
                time.sleep(4.0)
                self.cmd_q.put('start')
            threading.Thread(target=delayed, daemon=True).start()


def main():
    rclpy.init()
    node = FmsServer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        try:
            node.session.close()
        except (OSError, ValueError):
            pass
        node.httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
