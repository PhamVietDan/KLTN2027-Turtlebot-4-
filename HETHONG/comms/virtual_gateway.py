# ============================================================
# Virtual Gateway | Giao tiếp ẢO với robot ảo (thay thế UART + ESP32 Gateway)
# ============================================================
"""
Cùng interface CÔNG KHAI với comms/serial_gateway.py (connect, disconnect,
is_connected, set_robots, send_batch, pump_queues, set_pose, set_pose_all,
send_raw_line, các callback _on_*) để UI (HardwareDashboard) dùng CHUNG code
cho cả 2 chế độ — chỉ khác gateway được inject.

Khác biệt cốt lõi so với SerialGateway:
    - Không có cổng COM thật: connect() luôn thành công ngay lập tức.
    - Lệnh không ghi ra Serial — được đưa thẳng vào VirtualRobotSim, thực thi
      theo TICK (không phải wall-clock) theo đúng quy ước động học ảo.
    - Có thêm method tick(now_tick) — PHẢI được gọi mỗi tick logic (cùng
      nhịp với FleetManager.update_tick()) để tiến trình thực thi robot ảo.
      SerialGateway cũng có method tick() dạng no-op để dashboard gọi thống
      nhất, không cần biết đang chạy gateway nào.
    - Toàn bộ chuỗi lệnh gửi/nhận vẫn được LOG qua cùng comms/protocol.py và
      định dạng "@<id>,<PAYLOAD>" giống hệt Serial Monitor thực tế.
"""
import queue

from comms.protocol import build_command, build_set_pose
from comms.dispatch import StepDispatcher
from comms.runtime_braking import RuntimeBrakeMixin
from core.virtual_robot_sim import VirtualRobotSim
from config.settings import LOGIC_INTERVAL_MS
from config.simulation import load_settings


class VirtualGateway(RuntimeBrakeMixin):
    def __init__(self, simulation_settings=None):
        self.simulation_settings = simulation_settings or load_settings()
        self.brake_stop_cm = self.simulation_settings.brake_stop_cm
        self.brake_release_cm = self.simulation_settings.brake_release_cm
        self.connected = False
        self.ui_q = queue.Queue()
        self._on_serial_log = None       # callback(msg: str)
        self._on_robot_online = None     # callback(target: str)
        self._on_step = None             # callback(target, heading, count)
        self._on_pos_update = None       # callback(target, x, y, heading)
        self._on_batch_done = None       # callback(target: str)
        self._on_turn = None             # callback(target, direction)
        self._on_rfid = None             # callback(target, uid: str)
        self.robots = None                # dict tên -> RobotState (từ FleetManager)
        self._sims = {}                   # Dispatcher timeout includes configured motion and blocked-cell waiting.
        self.dispatcher = StepDispatcher(
            timeout_for=lambda cmds: sum(self.simulation_settings.command_ticks(cmd, LOGIC_INTERVAL_MS)
                                         for cmd in cmds) + self.simulation_settings.ticks(
                                             self.simulation_settings.blocked_timeout_s, LOGIC_INTERVAL_MS) + 20,
            warn=self._log,
        )
        self.dispatch_allow = None        # Runtime guard counts waits at occupied cells and competing claims.
        self._motion_targets = {}
        self.coop = None
        self._braked = {}
        self._braked_ticks = {}
        self._last_motion = {}
        self.audit_block_count = 0
        self._audit_logged = set()

    def set_robots(self, robots_dict):
        """Liên kết với dict robots từ FleetManager + khởi tạo robot ảo tương ứng."""
        self.robots = robots_dict
        self._sims = {
            name: VirtualRobotSim(name, r.x, r.y, r.heading, self.simulation_settings)
            for name, r in robots_dict.items()
        }
        self.dispatcher.reset()
        self._motion_targets.clear()
        self._braked.clear()
        self._braked_ticks.clear()
        self._last_motion.clear()
        self.audit_block_count = 0
        self._audit_logged.clear()

    # ============================================================
    # KẾT NỐI (ảo — luôn thành công, không cần cổng COM thật)
    # ============================================================
    def connect(self, port=None, baudrate=None):
        self.connected = True
        self._log(">>> CONNECTED to VIRTUAL GATEWAY (giao tiếp mô phỏng — không qua UART thật)")
        return True

    def disconnect(self):
        self.connected = False
        self._log(">>> DISCONNECTED (Virtual Gateway)")

    def is_connected(self):
        return self.connected

    def drain_events(self):
        """No-op trên VirtualGateway để bảo đảm tương thích giao diện với SerialGateway/MultiGateway."""
        pass

    def check_pending_acks(self):
        """No-op trên VirtualGateway."""
        pass

    def _braking_ready(self):
        return bool(self.connected and self.robots)

    def _pos_cm(self, robot):
        sim = self._sims.get(robot.name)
        if sim is not None:
            x, y, _ = sim.visual_pose()
        else:
            x, y = robot.x, robot.y
        return x * self.simulation_settings.cell_cm, y * self.simulation_settings.cell_cm

    # ============================================================
    # GỬI LỆNH
    # ============================================================
    def send_raw_line(self, cmd):
        if not cmd:
            return
        if self.connected:
            self._log(f">>> {cmd}")
            parts = cmd.split()
            if len(parts) == 2:
                sim = self._sims.get(parts[0])
                command = parts[1]
                if sim is not None:
                    if command == "!B":
                        sim.emergency_locked = True
                        self._motion_targets.pop(parts[0], None)
                    elif command == "!K":
                        sim.emergency_locked = False
                    elif command and all(ch in "FLR" for ch in command):
                        sim.accept_batch(list(command))
                    self._track_brake_command(cmd)
        else:
            self._log("ERR: CHƯA KẾT NỐI (Virtual Gateway)")

    def send_batch(self, robot_name, commands):
        """Gửi batch lệnh đến 1 robot ảo — log y hệt định dạng Serial thực tế."""
        if not self.connected:
            self._log("ERR: CHƯA KẾT NỐI (Virtual Gateway)")
            return False
        if not commands:
            return False
        msg = build_command(robot_name, commands).strip()
        self._log(f">>> SENT BATCH: {msg}")
        sim = self._sims.get(robot_name)
        if sim is not None:
            sim.accept_batch(list(commands))
        return True

    def pump_queues(self):
        """Send the full movement batch; guard each cell entry at runtime."""
        if not self.connected or not self.robots:
            return
        for name, r in self.robots.items():
            if r.wait_robot or not r.alive or not r.path_queue:
                continue
            if self.dispatch_allow is not None and not self.dispatch_allow(r):
                continue
            commands = []
            for command in r.path_queue:
                if command not in ('F', 'L', 'R'):
                    break
                commands.append(command)
            if name in self._braked:
                continue
            if commands and self.send_batch(name, commands):
                r.wait_robot = True
                r.hardware_busy_timeout = self.dispatcher.timeout_for(commands)
                r.path_queue = r.path_queue[len(commands):]

    def set_pose(self, target, x, y, heading):
        h = str(heading).strip().upper()
        if h not in ('N', 'E', 'S', 'W'):
            return
        msg = build_set_pose(target, x, y, h).strip()
        self._log(f">>> {msg}")
        sim = self._sims.get(target)
        if sim is not None:
            sim.x, sim.y, sim.heading = x, y, h
        # Robot ảo xác nhận POSACK ngay (không có độ trễ round-trip thật)
        rid = target.replace("ESP", "")
        self._log(f"@{rid},POSACK,{x},{y},{h}")
        if self.robots and target in self.robots:
            r = self.robots[target]
            r.x, r.y, r.heading = x, y, h
            r.sync_sub_from_grid()
        # Vị trí vừa được ghi đè bằng nguồn tin cậy hơn → nhả quyền in-flight cũ
        # (SAU khi đã ghi toạ độ — ô mới luôn được vị-trí-xác-nhận che phủ).
        self.dispatcher.force_release(target)
        self._motion_targets.pop(target, None)
        if self._on_pos_update:
            self._on_pos_update(target, x, y, h)

    def set_pose_all(self, start_poses, delay_callback=None):
        if not self.is_connected():
            self._log("ERR: CHƯA KẾT NỐI (Virtual Gateway)")
            return
        items = list(start_poses.items())
        self._log(">>> SETMAP START (VIRTUAL, sending START_POSE...)")

        def send_i(i=0):
            if i >= len(items):
                self._log(">>> SETMAP DONE (START_POSE -> ALL)")
                return
            name, (x, y, h) = items[i]
            self.set_pose(name, x, y, h)
            if delay_callback:
                delay_callback(10, lambda: send_i(i + 1))
            else:
                send_i(i + 1)

        send_i(0)

    # ============================================================
    # TICK — tiến trình thực thi robot ảo. PHẢI gọi mỗi tick logic
    # (không phải wall-clock timer riêng) để khớp mốc thời gian với
    # FleetManager.tick_counter.
    # ============================================================
    def tick(self, now_tick):
        if not self.connected or not self.robots:
            return

        def is_cell_free(x, y, exclude_name):
            holder = None
            for other_name, other_sim in self._sims.items():
                if other_name != exclude_name and (
                        (other_sim.x, other_sim.y) == (x, y)
                        or self._motion_targets.get(other_name) == (x, y)):
                    holder = other_name
                    break
            if holder is not None:
                self.audit_block_count += 1
                key = (exclude_name, x, y)
                if key not in self._audit_logged:
                    self._audit_logged.add(key)
                    self._log(f"[CHỜ ĐƯỜNG] {exclude_name} chờ ô ({x},{y}) do {holder} đang giữ.")
                return False
            self._motion_targets[exclude_name] = (x, y)
            return True

        for name, sim in list(self._sims.items()):
            before = sim.visual_pose()[:2]
            events = sim.tick(is_cell_free=lambda x, y, n=name: is_cell_free(x, y, n))
            if sim.visual_pose()[:2] != before:
                # Real feedback clears TURN on the first forward sub-step,
                # before a whole-cell STEP is completed.
                self._last_motion[name] = 'STEP'
            if any(ev[0] in ('STEP', 'BATCH_DONE') for ev in events):
                self._motion_targets.pop(name, None)
            if not events:
                continue
            rid = name.replace("ESP", "")
            for ev in events:
                kind = ev[0]

                if kind == 'ONLINE':
                    self._log(f"@{rid},ONLINE")
                    if name in self.robots:
                        r = self.robots[name]
                        if not r.alive:
                            r.alive = True
                            if self._on_robot_online:
                                self._on_robot_online(name)

                elif kind == 'STEP':
                    self._last_motion[name] = 'STEP'
                    _, heading, count = ev
                    self._log(f"@{rid},STEP,{heading},{count}")
                    if self._on_step:
                        self._on_step(name, heading, count)
                    elif name in self.robots:
                        r = self.robots[name]
                        r.heading = heading
                        r.step_backlog += count
                    if name in self.robots:
                        r = self.robots[name]
                        if hasattr(r, 'hardware_busy_timeout') and r.hardware_busy_timeout < 60:
                            r.hardware_busy_timeout = 60
                    self._maybe_scan_rfid(name, sim)

                elif kind == 'TURN':
                    self._last_motion[name] = 'TURN'
                    _, direction = ev
                    self._log(f"@{rid},TURN,{direction}")
                    # Gateway sở hữu việc cập nhật heading khi TURN (giống SerialGateway
                    # thật cập nhật r.heading ngay trong _read_loop) — callback _on_turn
                    # chỉ dùng để yêu cầu vẽ lại, không tự suy luận heading.
                    if name in self.robots:
                        r = self.robots[name]
                        r.heading = sim.heading
                        if hasattr(r, 'hardware_busy_timeout') and r.hardware_busy_timeout < 60:
                            r.hardware_busy_timeout = 60
                    if self._on_turn:
                        self._on_turn(name, direction)

                elif kind == 'BATCH_DONE':
                    self._log(f"@{rid},BATCH_DONE")
                    if name in self.robots:
                        r = self.robots[name]
                        if hasattr(r, 'wait_robot'):
                            r.wait_robot = False
                    if self._on_batch_done:
                        self._on_batch_done(name)
                    self.pump_queues()
                    self._maybe_scan_rfid(name, sim)

    def _maybe_scan_rfid(self, name, sim):
        """Robot ảo tự 'quét thẻ' khi đứng đúng ô có RFID — FleetManager.handle_rfid_scan
        vẫn tự xác thực trạng thái/toạ độ (y hệt luồng robot thật), nên gọi vô điều
        kiện tại đây không tạo shortcut nào cho việc xác nhận giao hàng."""
        from config.settings import RFID_DELIVERY_MAP
        coord = (sim.x, sim.y)
        for uid, info in RFID_DELIVERY_MAP.items():
            if info["coord"] == coord:
                rid = name.replace("ESP", "")
                self._log(f"@{rid},RFID,{uid}")
                if self._on_rfid:
                    self._on_rfid(name, uid)
                break

    # ============================================================
    # INTERNAL LOG
    # ============================================================
    def _log(self, msg):
        try:
            self.ui_q.put_nowait(msg)
        except Exception:
            pass
        if self._on_serial_log:
            try:
                self._on_serial_log(msg)
            except Exception:
                pass
