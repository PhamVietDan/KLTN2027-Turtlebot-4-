# ============================================================
# Trạng thái Robot | RobotState
# ============================================================
from config.settings import MAX_STUCK


class RobotState:
    def __init__(self, name, color, sub=6):
        self.name = name
        self.color = color
        self.x = 0; self.y = 0; self.heading = 'N'
        self.visual_heading = 'N'        # Hướng HIỂN THỊ (chỉ đổi khi thực sự tiến — tránh giật hoạt ảnh khi xoay logic)
        self.SUB = sub
        self.sx = self.x * self.SUB
        self.sy = self.y * self.SUB
        self.step_cnt = 0
        self._step_boundary_uncertain = False
        self.step_backlog = 0
        self.state = "IDLE"
        self.target_node = None
        self.future_delivery_logical_id = None
        self.current_job_pickup = None
        self.path_queue = []
        self.wait_timer = 0
        self.paused = False
        self.brake_active = False
        self.manual_override = False
        self.delivered_count = 0
        self.has_planned = False         # Theo dõi xem robot có đang theo plan CA* không
        self.stuck_counter = 0           # check robot kẹt để phát hiện nghẽn
        self.last_position = None
        self.MAX_STUCK = MAX_STUCK       # Optimized: faster replan when stuck
        # Cho hardware mode
        self.alive = False               # Robot có online không (simulation: set True ngay khi spawn)
        self.wait_robot = False          # Flow control: True = đang chờ BATCH_DONE
        self.last_rfid_event = None      # RFID event gần nhất
        # Legacy field: RFID no longer confirms or counts deliveries.
        self.scanned_delivery_rfid = None
        self.hardware_busy_timeout = 0   # Timeout chống kẹt UART (mất gói BATCH_DONE)
        self.last_seen = 0.0             # Mốc time.time() lần cuối nhận frame @n
                                         # (watchdog rớt kết nối dựa vào đây)

        # Metric tracking (dùng cho benchmark CSV)
        self.total_distance = 0          # Số lần thực hiện lệnh F (= số ô đã đi)
        self.total_wait_ticks = 0        # Số tick ở trạng thái WAIT
        self.total_stuck_events = 0      # Số lần chạm ngưỡng stuck (deadlock)

    def sync_sub_from_grid(self):
        self.sx = self.x * self.SUB
        self.sy = self.y * self.SUB

    def reset(self):
        self._step_boundary_uncertain = False
        self.x = 0; self.y = 0; self.heading = 'N'
        self.visual_heading = 'N'
        self.sx = 0; self.sy = 0
        self.step_backlog = 0
        self.path_queue.clear()
        self.state = "IDLE"
        self.target_node = None
        self.future_delivery_logical_id = None
        self.current_job_pickup = None
        self.wait_timer = 0
        self.paused = False
        self.brake_active = False
        self.manual_override = False
        self.delivered_count = 0
        self.last_rfid_event = None
        self.scanned_delivery_rfid = None   # xoá lần quét treo → tránh đơn giao ma
        self.has_planned = False
        self.stuck_counter = 0
        self.last_position = None
        self.total_distance = 0
        self.total_wait_ticks = 0
        self.total_stuck_events = 0
