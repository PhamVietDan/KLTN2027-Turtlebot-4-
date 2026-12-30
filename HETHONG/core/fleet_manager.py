# ============================================================
# Fleet Manager | Bộ não trung tâm điều phối
# Hợp nhất: base = Simulation (allocator pluggable, batch PSO dispatch,
# pickup_orders tập trung, deterministic spawn, cơ chế phá deadlock nâng cao)
# + ghép hardware_mode & xử lý RFID (Hardware)
# ============================================================
import random
import heapq
import time
from collections import Counter
from collections.abc import Set

import config.settings as settings
from config.settings import (
    WAIT_TIMER_PICK, WAIT_TIMER_DROP, TEST_DURATION,
    FRONT_LOOKAHEAD_CELLS, RESERVATION_KEEP_ACTIONS,
    CA_MAX_ALT_TARGETS,
)
from core.robot_state import RobotState
from core.brake_state import is_robot_braked
from algorithms.pso_allocator import PSO_TaskAllocator


class _RestCellsView(Set):
    """Membership view that excludes one robot without copying every other cell."""
    def __init__(self, counts, excluded):
        self.counts = counts
        self.excluded = excluded

    def __contains__(self, cell):
        return self.counts.get(cell, 0) > (1 if cell == self.excluded else 0)

    def __iter__(self):
        return (cell for cell in self.counts if cell in self)

    def __len__(self):
        return len(self.counts) - int(self.counts.get(self.excluded, 0) == 1)


class FleetManager:
    """Bộ não trung tâm: quản lý trạng thái robot + state machine điều phối.

    Dùng chung cho cả 2 chế độ REAL (hardware_mode=True, điều khiển robot thật
    qua SerialGateway) và SIMULATION (hardware_mode=False, tự thực thi lệnh nội
    bộ qua SimulationProxy). Việc chọn chế độ nào do main.py quyết định lúc khởi
    động, dựa trên config/run_mode.json.
    """

    def __init__(self, grid_n, traffic_mgr, coop_planner, robot_proxy, sub=10,
                 algorithm_mode="ca_pso", allocator_class=PSO_TaskAllocator,
                 simulation_settings=None):
        self.simulation_settings = simulation_settings
        self.wait_timer_pick = WAIT_TIMER_PICK
        self.wait_timer_drop = WAIT_TIMER_DROP
        if simulation_settings is not None:
            self.configure_handling_times(simulation_settings)
        self.grid_n = grid_n
        self.traffic_mgr = traffic_mgr
        self.coop_manager = coop_planner
        self.proxy = robot_proxy
        self.SUB = sub
        self.robots = {}
        self.statistics = None
        self.tick_counter = 0
        self.is_running = False
        # TẠM DỪNG: khác với is_running=False (dừng hẳn). Khi is_paused=True, robot
        # CHẠY NỐT path_queue đang có (pump lo) rồi đứng, server KHÔNG phân nhiệm/
        # KHÔNG lập kế hoạch mới. Giờ chạy được đóng băng (dashboard lo). Nhấn tiếp
        # tục → is_paused=False, mọi thứ chạy lại.
        self.is_paused = False
        self.start_time = None
        self.TEST_DURATION = TEST_DURATION
        self.algorithm_mode = algorithm_mode
        self.allocator_class = allocator_class  # None → fallback greedy per-robot

        # === HARDWARE MODE ===
        # Khi True: KHÔNG pop/execute commands từ path_queue trực tiếp; pump_queues
        # (SerialGateway) gửi TOÀN BỘ batch, vị trí chỉ update từ STEP feedback.
        self.hardware_mode = False

        # === RFID DELIVERY TRACKING (dùng khi hardware_mode=True) ===
        self.rfid_delivery_log = []       # Lịch sử: [{robot, uid, cell, time}, ...]
        self.rfid_cell_count = {}         # cell_id → số lần giao
        self.rfid_total_delivered = 0     # Tổng hàng khi tới đích; giữ tên cũ để tương thích dữ liệu.
        self._rfid_last_scan = {}
        self._delivery_cells_in_progress = {}
        self._completed_delivery_cells = {}

        # Hệ thống đơn hàng tập trung: mỗi pickup có 1 logical_id (địa chỉ giao)
        # hiện tại. Tất cả allocator đọc từ đây thay vì tự tính lấy.
        self.scenario = None
        self._scenario_orders = {}
        self._scenario_indices = {}
        self._init_pickup_orders()

    def configure_handling_times(self, parameters):
        self.wait_timer_pick = parameters.ticks(parameters.pickup_s, settings.LOGIC_INTERVAL_MS) if parameters.pickup_s else 0
        self.wait_timer_drop = parameters.ticks(parameters.drop_s, settings.LOGIC_INTERVAL_MS) if parameters.drop_s else 0

    def _init_pickup_orders(self):
        if self.scenario is not None:
            self._scenario_indices = {pickup: 0 for pickup in self._scenario_orders}
            self.pickup_orders = {pickup: orders[0] for pickup, orders in self._scenario_orders.items()}
            return
        _lids = [k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if len(v) > 0]
        if not _lids:
            _lids = list(range(1, 13))
        self.pickup_orders = {node: random.choice(_lids) for node in settings.PICKUP_NODES}

    # ============================================================
    # XỬ LÝ RFID — Thông tin thẻ phục vụ bù/kiểm tra, không xác nhận giao hàng
    # ============================================================
    def handle_rfid_scan(self, robot_name, uid):
        """Xử lý khi robot quét được thẻ RFID."""
        info = settings.RFID_DELIVERY_MAP.get(uid)
        if not info:
            return None

        # === RFID DEDUPLICATION === Không đếm trùng cùng UID+robot trong 2 giây
        now = (self.tick_counter * settings.LOGIC_INTERVAL_MS / 1000
               if self.simulation_settings is not None else time.time())
        dedup_key = f"{robot_name}:{uid}"
        if dedup_key in self._rfid_last_scan:
            if now - self._rfid_last_scan[dedup_key] < 2.0:
                return None  # Skip duplicate scan
        self._rfid_last_scan[dedup_key] = now

        cell_id = info["cell"]
        coord = info["coord"]
        cell_name = info["name"]
        # RFID is telemetry/compensation only. It never completes a delivery,
        # changes the job state or adds to any delivered counter.
        is_delivery = False

        record = {
            "robot": robot_name,
            "uid": uid,
            "cell": cell_id,
            "coord": coord,
            "name": cell_name,
            "time": time.time(),
            "count": self.rfid_cell_count.get(cell_id, 0),
            "is_delivery": is_delivery,
        }

        if robot_name in self.robots:
            r = self.robots[robot_name]
            r.last_rfid_event = record

        return record

    def _record_delivery_arrival(self, name, robot):
        """Count once on TO_DELIVERY -> DROPPING, independently of RFID reads."""
        coord = (robot.x, robot.y)
        info = next((item for item in settings.RFID_DELIVERY_MAP.values()
                     if item['coord'] == coord), None)
        if info is None:
            address = next((key for key, locations in settings.CONFIG_DELIVERY_LOCATIONS.items()
                            if coord in locations), None)
            info = {'cell': address, 'coord': coord, 'name': f'Ô giao {address}'}
        cell_id = info['cell']
        self.rfid_total_delivered += 1
        robot.delivered_count += 1
        if cell_id is not None:
            self.rfid_cell_count[cell_id] = self.rfid_cell_count.get(cell_id, 0) + 1
            self._delivery_cells_in_progress[name] = {'cell': cell_id, 'coord': coord}
        record = {'robot': name, 'uid': '', 'cell': cell_id, 'coord': coord,
                  'name': info['name'], 'time': time.time(),
                  'count': self.rfid_cell_count.get(cell_id, 0),
                  'is_delivery': True, 'source': 'arrival'}
        self.rfid_delivery_log.append(record)
        robot.scanned_delivery_rfid = None
        gateway = getattr(self.proxy, 'gateway', None)
        if gateway is not None:
            gateway._log(f">>> ĐÃ GIAO HÀNG! {name} tại {coord}; tổng {self.rfid_total_delivered} đơn.")

    # ============================================================
    # Re-assign đơn hàng cho 1 pickup vừa phục vụ xong.
    # Địa chỉ giao (1-12) chọn NGẪU NHIÊN — mô phỏng dòng đơn ngẫu nhiên.
    # (Việc chọn Ô cụ thể trong địa chỉ vẫn do resolve_best_delivery_node lo,
    # theo "gần nhất" — KHÔNG đổi.) Chỉ là bookkeeping đơn hàng, không ảnh
    # hưởng an toàn vận hành.
    # ============================================================
    def _reassign_pickup_order(self, pickup):
        if not pickup or pickup not in settings.PICKUP_NODES:
            return
        if self.scenario is not None:
            # Recorded orders advance on pickup, not delivery completion.
            return
        _lids = [k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if len(v) > 0]
        if not _lids:
            _lids = list(range(1, 13))
        self.pickup_orders[pickup] = random.choice(_lids)
        if self.statistics and self.statistics.active:
            self.statistics.offer_order(pickup)

    # ============================================================
    # SETUP ROBOTS
    # ============================================================
    def _take_scenario_order(self, robot):
        if self.statistics and self.statistics.active:
            self.statistics.order_taken(robot)
        if self.scenario is None:
            return
        pickup = robot.current_job_pickup
        orders = self._scenario_orders[pickup]
        robot.future_delivery_logical_id = self.pickup_orders[pickup]
        index = (self._scenario_indices[pickup] + 1) % len(orders)
        self._scenario_indices[pickup] = index
        self.pickup_orders[pickup] = orders[index]

    def set_scenario(self, scenario):
        self.scenario = scenario
        self._scenario_orders = ({tuple(entry['pickup']): list(entry['deliveries'])
                                 for entry in scenario['orders']} if scenario else {})
        self._init_pickup_orders()

    def reset_scenario_run(self, force=False):
        if self.scenario is None and not force:
            return
        if self.scenario is not None:
            self._init_pickup_orders()
        self.tick_counter = 0
        self.start_time = None
        self.is_paused = False
        self.rfid_total_delivered = 0
        self.rfid_cell_count.clear()
        self.rfid_delivery_log.clear()
        self._rfid_last_scan.clear()
        self._delivery_cells_in_progress.clear()
        self._completed_delivery_cells.clear()
        for robot in self.robots.values():
            robot.delivered_count = 0

    def setup_robots(self, count):
        self.robots.clear()
        self._delivery_cells_in_progress.clear()
        self._completed_delivery_cells.clear()
        self.tick_counter = 0
        self.coop_manager.reservations.clear()
        self.coop_manager.cell_seq.clear()   # ADG: xóa thứ tự-ô kế hoạch cũ

        if self.scenario is not None:
            self.reset_scenario_run()
            for i, (x, y, heading) in enumerate(self.scenario['spawn_pool'][:count]):
                name = f"ESP{i+1:02d}"
                robot = RobotState(name, "#15803D", sub=self.SUB)
                robot.x, robot.y, robot.heading = x, y, heading
                robot.visual_heading = heading
                robot.alive = True
                robot.sync_sub_from_grid()
                self.robots[name] = robot
                self.coop_manager.reservations[x, y, 0] = name
            return

        # Simulation owns its robot identities and spawn pool; hardware design
        # only configures physical robots.
        from core.spawn import fixed_spawn_pool
        for i, (x, y, heading) in enumerate(fixed_spawn_pool(self.coop_manager)[:count]):
            name = f"ESP{i+1:02d}"
            robot = RobotState(name, "#15803D", sub=self.SUB)
            robot.x, robot.y, robot.heading = x, y, heading
            robot.visual_heading = heading
            robot.alive = True
            robot.sync_sub_from_grid()
            self.robots[name] = robot
            self.coop_manager.reservations[x, y, 0] = name

    def take_delivery_departures(self, positions=None):
        """Emit a completed delivery once, after its robot leaves the drop cell."""
        departed = []
        for name, info in list(self._completed_delivery_cells.items()):
            robot = self.robots.get(name)
            if robot is None:
                del self._completed_delivery_cells[name]
            else:
                x, y = (positions or {}).get(name, (robot.x, robot.y))
                cx, cy = info["coord"]
                if abs(x - cx) > 1e-6 or abs(y - cy) > 1e-6:
                    departed.append(info)
                    del self._completed_delivery_cells[name]
        return departed

    def setup_robots_deterministic(self, count):
        """All simulation setup now uses fixed map-based initial positions."""
        self.setup_robots(count)

    def _nearest_alt_targets(self, r, candidates, exclude):
        alts = [candidate for candidate in candidates if candidate != exclude]
        alts.sort(key=lambda cell: abs(cell[0] - r.x) + abs(cell[1] - r.y))
        return alts[:max(1, CA_MAX_ALT_TARGETS)]

    def _build_deterministic_spawn_pool(self):
        valid_cells = set()
        for x in range(self.grid_n):
            for y in range(self.grid_n):
                if (x, y) not in settings.REMOVE_NODES:
                    if x not in settings.SKIP_COLS or y not in settings.SKIP_ROWS:
                        valid_cells.add((x, y))

        delivery_set = set(settings.DELIVERY_NODES)
        valid_cells -= delivery_set

        def min_dist_to_pickup(pos):
            return min(abs(pos[0] - p[0]) + abs(pos[1] - p[1]) for p in settings.PICKUP_NODES)

        sorted_cells = sorted(valid_cells, key=lambda pos: (min_dist_to_pickup(pos), pos[0], pos[1]))

        groups = {p: [] for p in settings.PICKUP_NODES}
        assigned = set()
        for cell in sorted_cells:
            if cell in settings.PICKUP_NODES:
                continue
            nearest_pickup = min(settings.PICKUP_NODES,
                                  key=lambda p: (abs(cell[0]-p[0]) + abs(cell[1]-p[1]), p[0], p[1]))
            groups[nearest_pickup].append(cell)

        spawn_pool = []
        pickup_list = sorted(settings.PICKUP_NODES)
        max_group_size = max(len(g) for g in groups.values()) if groups else 0
        for idx in range(max_group_size):
            for p in pickup_list:
                if idx < len(groups[p]):
                    cell = groups[p][idx]
                    if cell not in assigned:
                        spawn_pool.append(cell)
                        assigned.add(cell)

        return spawn_pool

    # ============================================================
    # UTILITY
    # ============================================================
    def get_path_cost(self, start_pose, target_xy):
        return self.coop_manager.get_heuristic(start_pose, target_xy)

    def resolve_best_delivery_node(self, logical_id, robot_instance):
        candidates = settings.CONFIG_DELIVERY_LOCATIONS.get(logical_id, [])
        if not candidates: return None
        occupied_targets = set()
        for name, r in self.robots.items():
            if name == robot_instance.name: continue
            if self.hardware_mode and not getattr(r, 'alive', True): continue
            occupied_targets.add((r.x, r.y))
            if r.target_node:
                occupied_targets.add(r.target_node)
        available = [pos for pos in candidates if pos not in occupied_targets]
        if not available: available = candidates
        best_node = None
        min_cost = float('inf')
        start_pose = (robot_instance.x, robot_instance.y, robot_instance.heading)
        for pos in available:
            cost = self.coop_manager.get_heuristic(start_pose, pos)
            if cost < min_cost:
                min_cost = cost
                best_node = pos
        return best_node if best_node else candidates[0]

    def _estimate_blocking_time(self, x, y, heading, robot_name):
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        dx, dy = DIR.get(heading, (0, 0))
        front_x, front_y = x + dx, y + dy
        for name, r in self.robots.items():
            if name == robot_name: continue
            # Bỏ qua robot chưa online trong hardware mode
            if self.hardware_mode and not getattr(r, 'alive', True): continue
            if (r.x, r.y) == (front_x, front_y):
                if r.state in ["PICKING", "DROPPING"]:
                    return r.wait_timer + 2
                elif r.path_queue:
                    return min(len(r.path_queue), 5)
                else:
                    return 3
        for t_offset in range(1, 10):
            key = (front_x, front_y, self.tick_counter + t_offset)
            if key not in self.coop_manager.reservations:
                return t_offset
        return 5

    def _has_free_neighbor(self, cx, cy, check_time):
        moves = [(0, 1), (0, -1), (1, 0), (-1, 0)]
        for dx, dy in moves:
            nx, ny = cx + dx, cy + dy
            allowed, _ = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if allowed:
                if (nx, ny, check_time) not in self.coop_manager.reservations:
                    return True
        return False

    def _is_adjacent_blocked_by_working(self, r, robot_name):
        """Kiểm tra: đích đến CÓ ngay sát bên VÀ đang bị robot PICKING/DROPPING chắn.
        Nếu True → ĐỨNG YÊN CHỜ — KHÔNG replan, KHÔNG xoay.
        Returns: int - Số tick cần chờ (0 nếu không bị chắn)
        """
        if not r.target_node:
            return 0
        tx, ty = r.target_node
        if abs(r.x - tx) + abs(r.y - ty) > 2:
            return 0
        for other_name, other_r in self.robots.items():
            if other_name == robot_name:
                continue
            # Bỏ qua robot chưa online trong hardware mode
            if self.hardware_mode and not getattr(other_r, 'alive', True):
                continue
            if (other_r.x, other_r.y) == (tx, ty) and other_r.state in ["PICKING", "DROPPING"]:
                return other_r.wait_timer + 2
        return 0

    def _is_front_blocked(self, r, robot_name):
        """Kiểm tra tối đa FRONT_LOOKAHEAD_CELLS ô phía trước (theo hướng đang
        quay) có robot nào đang đứng không. Nếu có → nên chờ thay vì xoay/reroute
        (robot thật đi chậm). Chỉ xét ô xa hơn khi đường tới nó THÔNG (không tường
        / không cấm chiều) — tránh "nhìn xuyên tường".
        Returns: int - Số tick nên chờ (0 nếu các ô trước đều trống)
        """
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        dx, dy = DIR.get(r.heading, (0, 0))
        if (dx, dy) == (0, 0):
            return 0
        cx, cy = r.x, r.y
        for _ in range(max(1, FRONT_LOOKAHEAD_CELLS)):
            nx, ny = cx + dx, cy + dy
            # Chỉ nhìn tiếp nếu bước từ ô hiện tại sang ô kế là hợp lệ (không tường)
            allowed, _traffic = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if not allowed:
                break
            for other_name, other_r in self.robots.items():
                if other_name == robot_name:
                    continue
                # Bỏ qua robot chưa online trong hardware mode (tránh đứng chờ robot ma)
                if self.hardware_mode and not getattr(other_r, 'alive', True):
                    continue
                if (other_r.x, other_r.y) == (nx, ny):
                    if other_r.state in ["PICKING", "DROPPING"]:
                        return other_r.wait_timer + 3
                    elif other_r.path_queue:
                        return min(len(other_r.path_queue) + 1, 8)
                    else:
                        return 3
            cx, cy = nx, ny  # bước sang ô kế để quét tiếp
        return 0

    def _attempt_escape(self, r, robot_name):
        moves = [(0, 1), (0, -1), (1, 0), (-1, 0)]
        random.shuffle(moves)
        for dx, dy in moves:
            nx, ny = r.x + dx, r.y + dy
            allowed, _ = self.traffic_mgr.is_valid_move((r.x, r.y), (nx, ny))
            if allowed:
                physical_free = True
                for o_name, o_r in self.robots.items():
                    if o_name != robot_name:
                        # Bỏ qua robot chưa online trong hardware mode
                        if self.hardware_mode and not getattr(o_r, 'alive', True):
                            continue
                        if (o_r.x, o_r.y) == (nx, ny):
                            physical_free = False
                            break
                        if o_r.path_queue and o_r.path_queue[0] == 'F':
                            DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
                            odx, ody = DIR.get(o_r.heading, (0, 0))
                            if (o_r.x + odx, o_r.y + ody) == (nx, ny):
                                physical_free = False
                                break

                if not physical_free:
                    continue

                if dx == 0 and dy == 1: head = 'N'
                elif dx == 0 and dy == -1: head = 'S'
                elif dx == 1 and dy == 0: head = 'E'
                else: head = 'W'

                cmds = []
                if r.heading != head:
                    if (r.heading == 'N' and head == 'S') or \
                       (r.heading == 'S' and head == 'N') or \
                       (r.heading == 'E' and head == 'W') or \
                       (r.heading == 'W' and head == 'E'):
                        cmds = ['L', 'L']
                    elif (r.heading == 'N' and head == 'W') or \
                         (r.heading == 'W' and head == 'S') or \
                         (r.heading == 'S' and head == 'E') or \
                         (r.heading == 'E' and head == 'N'):
                        cmds = ['L']
                    else:
                        cmds = ['R']
                cmds.append('F')

                duration = len(cmds)
                safe = True
                for t_offset in range(1, duration + 2):
                    if (nx, ny, self.tick_counter + t_offset) in self.coop_manager.reservations:
                        res = self.coop_manager.reservations[(nx, ny, self.tick_counter + t_offset)]
                        if res != robot_name:
                            safe = False
                            break
                if not safe:
                    continue

                r.path_queue = cmds
                self.coop_manager.clear_reservation(robot_name, self.tick_counter, (r.x, r.y))

                t = self.tick_counter
                self.coop_manager.reservations[(r.x, r.y, t)] = robot_name
                t += 1
                for _ in range(len(cmds) - 1):
                    self.coop_manager.reservations[(r.x, r.y, t)] = robot_name
                    t += 1
                self.coop_manager.reservations[(nx, ny, t)] = robot_name
                self.coop_manager.reservations[(nx, ny, t + 1)] = robot_name
                self.coop_manager.reservations[(nx, ny, t + 2)] = robot_name

                r.stuck_counter = 0
                return True
        return False

    def _occupied_rest_cells(self, exclude_name):
        """Ô đang bị robot khác ĐỨNG CHIẾM (chưa báo rời) — chặn CA* vạch đường
        xuyên qua. Bao gồm cả xe đang chờ batch nhưng đã bị phanh: wait_robot=True
        không có nghĩa xe vẫn đang di chuyển. Xe chạy bình thường dùng reservation.
        Nhờ vậy 'không giải phóng ô hiện tại cho tới khi robot báo đã rời' —
        ô chỉ hết chặn khi vị trí xác nhận (STEP) của chủ đổi sang ô khác.
        Chỉ áp ở hardware_mode; simulation trả rỗng (giữ nguyên hành vi)."""
        if not self.hardware_mode:
            return set()
        if getattr(self, '_indexed_rest_positions', None) is not None:
            return _RestCellsView(self._indexed_rest_counts, self._indexed_rest_positions.get(exclude_name))
        cells = set()
        for owner, zone in getattr(self, 'recovery_zones', {}).items():
            if owner != exclude_name:
                cells.update(zone)
        cells.update(cell for owner, cell in getattr(self, 'recovery_lost_cells', {}).items() if owner != exclude_name)
        for on, o in self.robots.items():
            if on == exclude_name:
                continue
            if not getattr(o, 'alive', True):
                continue
            if (getattr(o, 'wait_robot', False)
                    and not is_robot_braked(o, getattr(self.proxy, 'gateway', None))):
                continue
            cells.add((o.x, o.y))
        return cells

    # ============================================================
    # UPDATE TICK — Logic trung tâm điều phối
    # ============================================================
    def _run_algorithm(self, operation):
        if self.statistics and self.statistics.active:
            return self.statistics.timed_algorithm(operation)
        return operation()

    def _greedy_assignment(self, robot, name):
        best_cost, best_scenario = float('inf'), None
        for pickup in settings.PICKUP_NODES:
            occupied = any(other != name and r.target_node == pickup and r.state in ('TO_PICKUP', 'PICKING')
                           for other, r in self.robots.items())
            if occupied:
                continue
            lid = self.pickup_orders.get(pickup, 1)
            cost = self.coop_manager.get_heuristic((robot.x, robot.y, robot.heading), pickup)
            if cost < best_cost:
                best_cost = cost
                best_scenario = {'pickup': pickup, 'logical_id': lid}
        return best_scenario

    def update_tick(self):
        # Real traffic safety shares this thread. A difficult CA* query must
        # yield instead of delaying feedback/braking for seconds. Simulation
        # keeps its deterministic, unlimited search budget.
        budget = getattr(self, 'planning_budget_s', None)
        if budget is None:
            return self._update_tick()
        previous = self.coop_manager.planning_deadline
        self.coop_manager.planning_deadline = time.perf_counter() + budget
        try:
            return self._update_tick()
        finally:
            self.coop_manager.planning_deadline = previous

    def _update_tick(self):
        if not self.is_running:
            return None

        self.tick_counter += 1
        if self.hardware_mode and getattr(self, 'index_rest_cells', False):
            # In the isolated worker, feedback is applied between ticks. Only a
            # busy timeout can add a resting robot during this synchronous tick.
            self._indexed_rest_positions = {name: (robot.x, robot.y)
                                            for name, robot in self.robots.items()
                                            if robot.alive and (not robot.wait_robot
                                                or is_robot_braked(robot, getattr(self.proxy, 'gateway', None)))}
            self._indexed_rest_counts = Counter(self._indexed_rest_positions.values())

        # Benchmark: dừng theo SỐ TICK (không phải wall-clock) để so sánh công bằng
        # giữa các thuật toán/tốc độ chạy khác nhau (đúng cách hiệu chuẩn báo cáo mục 4.2.1)
        # Dọn dẹp đặt chỗ.
        #  - MODE REAL: truyền vị trí THẬT → xóa THUẦN theo tiến độ vật lý (robot đã
        #    đi qua ô nào thì nhả ô đó NGAY, không chờ đủ tick). Tham số tick bị bỏ
        #    qua ở nhánh này (RESERVATION_KEEP_ACTIONS chỉ còn tác dụng cho SIM).
        #  - MODE SIMULATION: robot_positions=None → giữ luật cũ thuần tick.
        keep = RESERVATION_KEEP_ACTIONS * max(1, self.coop_manager.action_ticks)
        robot_positions = ({n: (rr.x, rr.y) for n, rr in self.robots.items()}
                           if self.hardware_mode else None)
        self.coop_manager.clear_old_reservations(self.tick_counter - keep, robot_positions)

        # Xử lý assignment hàng loạt ban đầu (PSO Batch — 1 lần/tick cho cả đàn IDLE)
        # PSO và các đối chứng kế thừa cùng giao diện batch; chạy một lần cho cả nhóm
        # xe rảnh, độc lập với planner đang chọn (CA* hoặc A*).
        batch_assignments = {}
        is_batch_allocator = (self.allocator_class is not None
                              and issubclass(self.allocator_class, PSO_TaskAllocator))
        if is_batch_allocator and not self.is_paused:
            idle_robots = [r for n, r in self.robots.items()
                           if r.state == "IDLE" and not r.paused and not getattr(r, 'recovering', False) and (not self.hardware_mode or r.alive)]
            if idle_robots:
                batch_assignments = self._run_algorithm(
                    lambda: self.allocator_class(self).run(idle_robots, self.tick_counter))

        # Robot nào bị kẹt lâu nhất được xử lý trước — phá vỡ deadlock do thứ tự tĩnh
        sorted_robots = sorted(self.robots.items(), key=lambda item: item[1].stuck_counter, reverse=True)

        for name, r in sorted_robots:
            # Lưu ý: step_backlog là bộ đếm HOẠT ẢNH (chỉ dùng bởi _anim_tick của UI
            # để nội suy sprite trượt giữa 2 ô) — KHÔNG gate logic điều phối theo nó,
            # nếu không state machine sẽ đứng hình khi chạy headless (không có UI
            # animation loop nào decrement giá trị này).
            if r.paused or getattr(r, 'recovering', False):
                continue

            # === HARDWARE: Robot chưa online → KHÔNG xử lý ===
            # Tránh tính path từ vị trí START_POSE khi robot thật ở vị trí khác
            if self.hardware_mode and not r.alive:
                continue

            # === TẠM DỪNG ===
            # Ngay lập tức KHÔNG xử lý gì thêm cho robot: KHÔNG lập kế hoạch mới,
            # KHÔNG đụng path_queue, KHÔNG timeout. path_queue được GIỮ NGUYÊN để
            # gửi tiếp khi Tiếp tục. Robot tự chạy nốt batch ĐÃ NHẬN (BATCH_DONE
            # cập nhật từ luồng serial) rồi đứng. Chỉ giữ chỗ ô hiện tại.
            # (Việc CHẶN gửi batch mới do _dispatch_allow lo — pump không gửi khi paused.)
            if self.is_paused:
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                continue

            # === HARDWARE MODE: Robot đang chờ BATCH_DONE từ phần cứng ===
            if self.hardware_mode and r.wait_robot:
                if hasattr(r, 'hardware_busy_timeout'):
                    r.hardware_busy_timeout -= 1
                    if r.hardware_busy_timeout <= 0:
                        if self.statistics and self.statistics.active:
                            self.statistics.timeout(r)
                        r.wait_robot = False
                        if (getattr(self, '_indexed_rest_positions', None) is not None
                                and name not in self._indexed_rest_positions):
                            self._indexed_rest_positions[name] = (r.x, r.y)
                            self._indexed_rest_counts[r.x, r.y] += 1
                        # KHÔNG reset stuck_counter — để cơ chế phá deadlock
                        # (escape/replan ở ngưỡng 15/20/150) vẫn hoạt động khi
                        # robot timeout nhiều lần liên tiếp. Reset ở đây từng khiến
                        # robot kẹt vĩnh viễn tại nút cổ chai (VD (8,10)) vì
                        # stuck_counter luôn bắt đầu từ 0, không bao giờ chạm ngưỡng.
                        # Xóa path_queue cũ: reservation đã hết hạn, path cũ có thể
                        # xung đột với robot khác đã replan trong lúc chờ.
                        r.path_queue.clear()
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                if r.wait_robot:
                    continue

            if r.wait_timer > 0:
                for t_offset in range(r.wait_timer + 2):
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_offset)] = name
                r.wait_timer -= 1
                continue

            # Stuck detection
            current_pos = (r.x, r.y)
            if r.last_position == current_pos:
                r.stuck_counter += 1
            else:
                r.stuck_counter = 0
                r.last_position = current_pos

            # Tier 2.5: Physical Escape (Breaking Cyclical Deadlocks)
            if r.stuck_counter >= 15 and r.stuck_counter % 3 == 0:
                if self._attempt_escape(r, name):
                    r.total_stuck_events += 1
                    continue

            # Tier 3: Hard Reset hoặc Soft Reset
            if r.stuck_counter >= 20 and r.state not in ["IDLE", "PICKING", "DROPPING", "TO_DELIVERY"]:
                r.path_queue.clear()
                r.state = "IDLE"
                r.target_node = None
                r.current_job_pickup = None
                r.future_delivery_logical_id = None
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                r.stuck_counter = 0
                r.total_stuck_events += 1
                continue
            elif r.stuck_counter >= 25 and r.state == "TO_DELIVERY":
                # Không làm rơi kiện hàng, nhưng ép reset đường đi và chọn đài trả mới
                r.path_queue.clear()
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                r.stuck_counter = 10
                r.total_stuck_events += 1

                # Plow: Vô hiệu hóa path của các robot xung quanh (stuck thấp hơn) để nhường đường
                for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0), (1, 1), (-1, -1), (1, -1), (-1, 1)]:
                    nx, ny = r.x + dx, r.y + dy
                    for o_name, o_r in self.robots.items():
                        if o_name != name and o_r.x == nx and o_r.y == ny and o_r.stuck_counter < 15:
                            o_r.path_queue.clear()
                            self.coop_manager.clear_reservation(o_name, self.tick_counter, (o_r.x, o_r.y))
                            self.coop_manager.reservations[(o_r.x, o_r.y, self.tick_counter)] = o_name
                            self.coop_manager.reservations[(o_r.x, o_r.y, self.tick_counter + 1)] = o_name
                # Không continue — để state machine tự động replan ngay lập tức

            # Tier 1: Soft Replan
            if r.stuck_counter == r.MAX_STUCK and r.path_queue:
                r.path_queue.clear()
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                # KHÔNG reset stuck_counter — để nó tiếp tục đếm lên Tầng 2/3

            # 1. Execute path queue
            if r.path_queue:
                if r.target_node and (r.x, r.y) == r.target_node:
                    r.path_queue.clear()
                    self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                elif self.hardware_mode:
                    # === HARDWARE MODE ===
                    # Chỉ xử lý WAIT (ý nghĩa trên server); F/L/R giữ nguyên trong
                    # queue để pump_queues (SerialGateway) gửi cả batch xuống robot
                    # thật — vị trí CHỈ update từ STEP/POS feedback, không tự pop.
                    cmd = r.path_queue[0] if r.path_queue else None
                    if cmd == 'WAIT':
                        r.path_queue.pop(0)
                        r.total_wait_ticks += 1
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        continue
                    else:
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        # Nhường lệnh di chuyển cho pump_queues (gateway) xử lý
                else:
                    cmd = r.path_queue.pop(0)
                    if cmd == 'WAIT':
                        r.total_wait_ticks += 1
                        wait_count = 1
                        for next_cmd in r.path_queue:
                            if next_cmd == 'WAIT': wait_count += 1
                            else: break
                        if wait_count >= 10:
                            r.path_queue.clear()
                            self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        else:
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                            continue
                    else:
                        if cmd == 'F':
                            r.total_distance += 1
                        self.proxy.execute_command(r, cmd, name, self.robots, self.tick_counter, self.coop_manager)
                        continue

            # 2. State Machine
            if r.manual_override:
                continue

            # Ô bị robot khác đang ĐỨNG chiếm → CA* né, không vạch đường xuyên qua.
            blocked = self._occupied_rest_cells(name)

            if r.state == "IDLE":
                # Lấy kết quả từ batch PSO (nếu có), hoặc fallback per-robot
                if name in batch_assignments:
                    best_scenario = batch_assignments[name]
                elif self.allocator_class and not is_batch_allocator:
                    # Allocator khác (Hungarian, Random, PSO cơ bản, ...) chạy per-robot
                    best_scenario = self._run_algorithm(
                        lambda: self.allocator_class((r.x, r.y, r.heading), r.heading, self, name).run())
                else:
                    # Fallback greedy: robot vừa IDLE nhưng không có batch assignment
                    best_scenario = self._run_algorithm(lambda: self._greedy_assignment(r, name))
                    if best_scenario is None:
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                        self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                        continue
                pickup = best_scenario['pickup']
                future_l_id = best_scenario['logical_id']
                if pickup:
                    r.target_node = pickup
                    r.future_delivery_logical_id = future_l_id
                    r.current_job_pickup = pickup
                    if (r.x, r.y) == pickup:
                        r.state = "PICKING"
                        self._take_scenario_order(r)
                        r.wait_timer = 0
                    else:
                        self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                        path, states = self.coop_manager.find_path_space_time(
                            (r.x, r.y, r.heading), pickup, self.tick_counter, name, blocked_cells=blocked)
                        if path is not None:
                            r.path_queue = path
                            start_pos = (r.x, r.y, r.heading, self.tick_counter)
                            self.coop_manager.reserve_path(name, states, 0, start_pos)
                            r.state = "TO_PICKUP"
                        else:
                            best_alt_path = None
                            best_alt_pickup = None
                            best_alt_states = None
                            best_alt_len = float('inf')
                            has_exit = self._has_free_neighbor(r.x, r.y, self.tick_counter + 1)
                            if has_exit:
                                for alt_pickup in self._nearest_alt_targets(r, settings.PICKUP_NODES, pickup):
                                    alt_path, alt_states = self.coop_manager.find_path_space_time(
                                        (r.x, r.y, r.heading), alt_pickup, self.tick_counter, name, blocked_cells=blocked)
                                    if alt_path is not None and len(alt_path) < best_alt_len:
                                        best_alt_len = len(alt_path)
                                        best_alt_path = alt_path
                                        best_alt_pickup = alt_pickup
                                        best_alt_states = alt_states
                            if best_alt_path is not None:
                                r.path_queue = best_alt_path
                                r.target_node = best_alt_pickup
                                r.current_job_pickup = best_alt_pickup
                                start_pos = (r.x, r.y, r.heading, self.tick_counter)
                                self.coop_manager.reserve_path(name, best_alt_states, 0, start_pos)
                                r.state = "TO_PICKUP"
                            else:
                                r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                                for t_off in range(5):
                                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "TO_PICKUP":
                if (r.x, r.y) == r.target_node:
                    r.state = "PICKING"
                    self._take_scenario_order(r)
                    r.wait_timer = self.wait_timer_pick
                else:
                    adj_wait = self._is_adjacent_blocked_by_working(r, name)
                    if adj_wait > 0:
                        wait_ticks = min(adj_wait, 8)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    front_wait = self._is_front_blocked(r, name)
                    if front_wait > 0:
                        wait_ticks = min(front_wait, 5)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), r.target_node, self.tick_counter, name, blocked_cells=blocked)
                    if path is not None:
                        r.path_queue = path
                        start_pos = (r.x, r.y, r.heading, self.tick_counter)
                        self.coop_manager.reserve_path(name, states, 0, start_pos)
                    else:
                        blocking_time = self._estimate_blocking_time(r.x, r.y, r.heading, name)
                        best_alt_path = None
                        best_alt_pickup = None
                        best_alt_states = None
                        best_alt_len = float('inf')

                        for alt_pickup in self._nearest_alt_targets(r, settings.PICKUP_NODES, r.target_node):
                            alt_path, alt_states = self.coop_manager.find_path_space_time(
                                (r.x, r.y, r.heading), alt_pickup, self.tick_counter, name, blocked_cells=blocked)
                            if alt_path is not None and len(alt_path) < best_alt_len:
                                best_alt_len = len(alt_path)
                                best_alt_path = alt_path
                                best_alt_pickup = alt_pickup
                                best_alt_states = alt_states
                        if blocking_time <= 8:
                            wait_ticks = min(blocking_time + 2, 8)
                            r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                            for t_offset in range(wait_ticks + 2):
                                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_offset)] = name
                        elif best_alt_path is not None and best_alt_len < blocking_time:
                            r.path_queue = best_alt_path
                            r.target_node = best_alt_pickup
                            r.current_job_pickup = best_alt_pickup
                            start_pos = (r.x, r.y, r.heading, self.tick_counter)
                            self.coop_manager.reserve_path(name, best_alt_states, 0, start_pos)
                        else:
                            escaped = False
                            if r.stuck_counter > 16:
                                escaped = self._attempt_escape(r, name)
                            if not escaped:
                                r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                                for t_off in range(5):
                                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "PICKING":
                l_id = r.future_delivery_logical_id
                if l_id is None:
                    _avail_lids = [k for k, v in settings.CONFIG_DELIVERY_LOCATIONS.items() if len(v) > 0]
                    l_id = random.choice(_avail_lids if _avail_lids else list(range(1, 13)))
                real_delivery_node = self.resolve_best_delivery_node(l_id, r)
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                has_exit = self._has_free_neighbor(r.x, r.y, self.tick_counter + 1)
                path, states = (None, None)
                if has_exit:
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), real_delivery_node, self.tick_counter, name, blocked_cells=blocked)
                if path is not None:
                    r.path_queue = path
                    start_pos = (r.x, r.y, r.heading, self.tick_counter)
                    self.coop_manager.reserve_path(name, states, 0, start_pos)
                    r.target_node = real_delivery_node
                    r.state = "TO_DELIVERY"
                else:
                    r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                    r.target_node = real_delivery_node
                    r.state = "TO_DELIVERY"
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name
                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 2)] = name

            elif r.state == "TO_DELIVERY":
                # Đã tới đích VÀ (ở mode REAL) đã báo BATCH_DONE — tức robot đã
                # DỪNG HẲN, không còn chạy nốt lệnh. Giờ trả hàng đếm từ đây.
                if (r.x, r.y) == r.target_node and not (
                        self.hardware_mode and getattr(r, 'wait_robot', False)):
                    r.state = "DROPPING"
                    r.wait_timer = self.wait_timer_drop

                    self._record_delivery_arrival(name, r)

                else:
                    adj_wait = self._is_adjacent_blocked_by_working(r, name)
                    if adj_wait > 0:
                        wait_ticks = min(adj_wait, 8)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    front_wait = self._is_front_blocked(r, name)
                    if front_wait > 0:
                        wait_ticks = min(front_wait, 5)
                        r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                        for t_off in range(wait_ticks + 2):
                            self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name
                        continue
                    self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                    path, states = self.coop_manager.find_path_space_time(
                        (r.x, r.y, r.heading), r.target_node, self.tick_counter, name, blocked_cells=blocked)
                    if path is not None:
                        r.path_queue = path
                        start_pos = (r.x, r.y, r.heading, self.tick_counter)
                        self.coop_manager.reserve_path(name, states, 0, start_pos)
                    else:
                        found_alternative = False
                        l_id = r.future_delivery_logical_id
                        if l_id and l_id in settings.CONFIG_DELIVERY_LOCATIONS:
                            for alt_delivery in settings.CONFIG_DELIVERY_LOCATIONS[l_id]:
                                if alt_delivery == r.target_node: continue
                                alt_path, alt_states = self.coop_manager.find_path_space_time(
                                    (r.x, r.y, r.heading), alt_delivery, self.tick_counter, name, blocked_cells=blocked)
                                if alt_path is not None:
                                    r.path_queue = alt_path
                                    r.target_node = alt_delivery
                                    start_pos = (r.x, r.y, r.heading, self.tick_counter)
                                    self.coop_manager.reserve_path(name, alt_states, 0, start_pos)
                                    found_alternative = True
                                    break
                        if not found_alternative:
                            alt_count = 0
                            for other_l_id in (settings.CONFIG_DELIVERY_LOCATIONS.keys()
                                               if self.scenario is None else []):
                                if other_l_id == l_id: continue
                                if alt_count >= 3: break
                                alt_count += 1
                                for alt_delivery in settings.CONFIG_DELIVERY_LOCATIONS[other_l_id]:
                                    alt_path, alt_states = self.coop_manager.find_path_space_time(
                                        (r.x, r.y, r.heading), alt_delivery, self.tick_counter, name, blocked_cells=blocked)
                                    if alt_path is not None:
                                        r.path_queue = alt_path
                                        r.target_node = alt_delivery
                                        r.future_delivery_logical_id = other_l_id
                                        start_pos = (r.x, r.y, r.heading, self.tick_counter)
                                        self.coop_manager.reserve_path(name, alt_states, 0, start_pos)
                                        found_alternative = True
                                        break
                                if found_alternative: break
                        if not found_alternative:
                            escaped = False
                            if r.stuck_counter > 16:
                                escaped = self._attempt_escape(r, name)
                            if not escaped:
                                r.path_queue.clear()   # KHONG sinh WAIT: dung yen do khong co lenh, tick sau tu replan
                                for t_off in range(5):
                                    self.coop_manager.reservations[(r.x, r.y, self.tick_counter + t_off)] = name

            elif r.state == "DROPPING":
                # Waiting has finished; keep the cell pending until actual departure.
                # A raw RFID scan while passing through never reaches this branch.
                coord = (r.x, r.y)
                if self.statistics and self.statistics.active:
                    self.statistics.complete(r, coord)
                delivery = self._delivery_cells_in_progress.pop(name, None)
                if delivery and delivery["coord"] == coord:
                    self._completed_delivery_cells[name] = delivery
                pickup = r.current_job_pickup
                r.state = "IDLE"
                r.target_node = None
                r.future_delivery_logical_id = None
                r.current_job_pickup = None
                self._reassign_pickup_order(pickup)
                self.coop_manager.clear_reservation(name, self.tick_counter, (r.x, r.y))
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter)] = name
                self.coop_manager.reservations[(r.x, r.y, self.tick_counter + 1)] = name

        return None

    # ============================================================
    # PATHFINDING CŨ CHO MANUAL MODE
    # ============================================================
    def find_path_old(self, start_pose, target_xy):
        """Backup hàm A* cũ cho chế độ Manual"""
        sx, sy, sh = start_pose
        tx, ty = target_xy
        if (sx, sy) == (tx, ty): return []
        queue = []
        heapq.heappush(queue, (0, 0, sx, sy, sh, []))
        visited_costs = {}
        DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
        LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
        RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}
        while queue:
            _, cost, cx, cy, ch, path = heapq.heappop(queue)
            if (cx, cy) == (tx, ty): return path
            state = (cx, cy, ch)
            if state in visited_costs and visited_costs[state] <= cost: continue
            visited_costs[state] = cost
            dx, dy = DIR[ch]
            nx, ny = cx + dx, cy + dy
            allowed, penalty = self.traffic_mgr.is_valid_move((cx, cy), (nx, ny))
            if allowed and not any((nx, ny) in zone for zone in getattr(self, 'recovery_zones', {}).values()):
                new_cost = cost + penalty
                heuristic = (abs(nx - tx) + abs(ny - ty))
                heapq.heappush(queue, (new_cost + heuristic, new_cost, nx, ny, ch, path + ['F']))
            nh = RIGHT[ch]; new_cost = cost + 2
            heapq.heappush(queue, (new_cost + abs(cx-tx)+abs(cy-ty), new_cost, cx, cy, nh, path + ['R']))
            nh = LEFT[ch]; new_cost = cost + 2
            heapq.heappush(queue, (new_cost + abs(cx-tx)+abs(cy-ty), new_cost, cx, cy, nh, path + ['L']))
        return None
