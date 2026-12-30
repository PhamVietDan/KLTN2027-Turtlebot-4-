# ============================================================
# Virtual Robot Sim | Mô hình robot ẢO — thực thi lệnh theo TICK
# ============================================================
"""Execute F/L/R using distances, velocities and acceleration from simulation settings.
Motion time advances in fixed logic intervals. Consecutive forward commands share
one velocity profile, without stopping at intermediate cells; turns are 90 degrees.
Logical grid coordinates update at completion, while visual_pose exposes
progress during the command. Feedback follows the hardware gateway interface.
"""
from config.settings import LOGIC_INTERVAL_MS
from config.simulation import load_settings

_DIR = {'N': (0, 1), 'E': (1, 0), 'S': (0, -1), 'W': (-1, 0)}
_LEFT = {'N': 'W', 'W': 'S', 'S': 'E', 'E': 'N'}
_RIGHT = {'N': 'E', 'E': 'S', 'S': 'W', 'W': 'N'}


class VirtualRobotSim:
    """1 robot ảo — thực thi batch lệnh theo tick, sinh sự kiện phản hồi."""

    def __init__(self, name, x, y, heading, simulation_settings=None):
        self.settings = simulation_settings or load_settings()
        self.name = name
        self.x = x
        self.y = y
        self.heading = heading
        self.pending_commands = []
        self.emergency_locked = False
        self.current_cmd = None
        self.ticks_left = 0
        self.command_total_ticks = 0
        self._forward_cells = 0
        self._forward_completed = 0
        self._motion_distance = 0.0
        self.online = False
        self._startup_ticks_left = self.settings.ticks(self.settings.startup_s, LOGIC_INTERVAL_MS)
        self._blocked_streak = 0  # số tick liên tiếp bị chặn bởi is_cell_free

    def accept_batch(self, commands):
        """Nhận thêm 1 batch lệnh mới (giống ESP32 nhận gói UART)."""
        self.pending_commands.extend(commands)
        if self.current_cmd is None:
            self._start_next()

    def _start_next(self):
        """Bắt đầu lệnh kế tiếp trong hàng đợi. Trả False nếu hàng đợi đã rỗng (batch xong)."""
        self._blocked_streak = 0
        if not self.pending_commands:
            self.current_cmd = None
            return False
        self.current_cmd = self.pending_commands.pop(0)
        self._forward_cells = 0
        self._forward_completed = 0
        self._motion_distance = 0.0
        if self.current_cmd == 'F':
            self._forward_cells = 1
            while self.pending_commands and self.pending_commands[0] == 'F':
                self.pending_commands.pop(0)
                self._forward_cells += 1
            self.ticks_left = self.settings.ticks(
                self.settings.move_seconds_for(self._forward_cells), LOGIC_INTERVAL_MS)
        else:
            self.ticks_left = self.settings.command_ticks(self.current_cmd, LOGIC_INTERVAL_MS)
        self.command_total_ticks = self.ticks_left
        return True

    def visual_pose(self):
        x, y = float(self.x), float(self.y)
        angle = {'N': 0.0, 'E': 90.0, 'S': 180.0, 'W': 270.0}[self.heading]
        if self.current_cmd is not None and self.command_total_ticks:
            elapsed = (self.command_total_ticks - self.ticks_left) * LOGIC_INTERVAL_MS / 1000
            if self.current_cmd == 'F':
                progress = self._motion_distance - self._forward_completed
                dx, dy = _DIR[self.heading]
                x += dx * progress
                y += dy * progress
            elif self.current_cmd in ('L', 'R'):
                progress = min(1.0, elapsed / self.settings.turn_seconds)
                angle += (-90 if self.current_cmd == 'L' else 90) * progress
        return x, y, angle

    def tick(self, is_cell_free=None):
        """Advance motion and emit per-cell STEP, TURN, and final BATCH_DONE events.

        The gateway checks and claims the next cell before motion enters it.
        Occupied cells pause progress; a bounded wait aborts the remaining batch
        so the fleet can replan instead of staying locked in wait_robot forever.
        """
        events = []

        if not self.online:
            self._startup_ticks_left -= 1
            if self._startup_ticks_left <= 0:
                self.online = True
                events.append(('ONLINE',))
            return events

        if self.emergency_locked or self.current_cmd is None:
            return events

        # Wait at the current cell before entering an occupied destination.
        if self.current_cmd == 'F' and is_cell_free is not None:
            dx, dy = _DIR[self.heading]
            if not is_cell_free(self.x + dx, self.y + dy):
                self._blocked_streak += 1
                if self._blocked_streak >= self.settings.ticks(self.settings.blocked_timeout_s, LOGIC_INTERVAL_MS):
                    self.pending_commands.clear()
                    self.current_cmd = None
                    self._blocked_streak = 0
                    events.append(('BATCH_DONE',))
                return events
            self._blocked_streak = 0

        self.ticks_left -= 1
        cmd = self.current_cmd
        if cmd == 'F':
            elapsed = (self.command_total_ticks - self.ticks_left) * LOGIC_INTERVAL_MS / 1000
            distance = self.settings.move_fraction(elapsed, self._forward_cells) * self._forward_cells
            # Cross at most one cell per tick, so every entry receives a runtime check.
            self._motion_distance = min(distance, self._forward_completed + 1)
            if self._motion_distance < self._forward_completed + 1 - 1e-9:
                return events
            dx, dy = _DIR[self.heading]
            nx, ny = self.x + dx, self.y + dy
            self.x, self.y = nx, ny
            self._forward_completed += 1
            events.append(('STEP', self.heading, 1))
            if self._forward_completed < self._forward_cells:
                return events
        elif cmd == 'L':
            if self.ticks_left > 0:
                return events
            self.heading = _LEFT[self.heading]
            events.append(('TURN', 'L'))
        elif cmd == 'R':
            if self.ticks_left > 0:
                return events
            self.heading = _RIGHT[self.heading]
            events.append(('TURN', 'R'))

        has_more = self._start_next()
        if not has_more:
            events.append(('BATCH_DONE',))
        return events
