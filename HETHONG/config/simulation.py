"""Physical parameters for simulation, independent of the hardware settings."""
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

SETTINGS_FILE = Path(__file__).with_name("simulation.json")


@dataclass(frozen=True)
class SimulationSettings:
    cell_cm: float = 15.0
    vehicle_width_cm: float = 8.7
    vehicle_length_cm: float = 10.0
    localization_from_rear_cm: float = 3.5
    brake_stop_cm: float = 30.0
    brake_release_cm: float = 40.0
    speed_cm_s: float = 25.0
    acceleration_cm_s2: float = 200.0
    turn_deg_s: float = 90.0
    pickup_s: float = 2.0
    drop_s: float = 2.0
    startup_s: float = 0.5
    blocked_timeout_s: float = 2.0
    recall_radius_cm: float = 30.0
    signal_loss_s: float = 4.0
    reconnect_retry_s: float = 5.0

    def __post_init__(self):
        limits = {
            "cell_cm": (1, 1000), "speed_cm_s": (0.1, math.inf),
            "vehicle_width_cm": (0.1, 1000), "vehicle_length_cm": (0.1, 1000),
            "localization_from_rear_cm": (0, 1000),
            "brake_stop_cm": (0.1, 10000), "brake_release_cm": (0.1, 10000),
            "acceleration_cm_s2": (0.1, math.inf), "turn_deg_s": (1, math.inf),
            "pickup_s": (0, 300), "drop_s": (0, 300),
            "startup_s": (0, 60), "blocked_timeout_s": (0.1, 300),
            "recall_radius_cm": (0.1, 10000),
            "signal_loss_s": (0.1, 3600), "reconnect_retry_s": (0.1, 3600),
        }
        for key, (low, high) in limits.items():
            value = getattr(self, key)
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f"Invalid simulation setting: {key}")
            if not math.isfinite(value) or not low <= value <= high:
                raise ValueError(f"Simulation setting out of range: {key}")
        if self.localization_from_rear_cm > self.vehicle_length_cm:
            raise ValueError('Khoảng cách điểm định vị tới đuôi không được vượt chiều dài xe.')
        if self.brake_release_cm <= self.brake_stop_cm:
            raise ValueError('Khoảng cách nhả phanh phải lớn hơn khoảng cách phanh.')

    @property
    def vehicle_front_cm(self):
        return self.vehicle_length_cm - self.localization_from_rear_cm

    def body_corners_cm(self, x, y, angle_deg):
        """Body footprint around the localization point; angle 0=N, 90=E."""
        angle = math.radians(angle_deg)
        forward = (math.sin(angle), math.cos(angle))
        right = (math.cos(angle), -math.sin(angle))
        half_width = self.vehicle_width_cm / 2
        return [(x + side * right[0] + along * forward[0],
                 y + side * right[1] + along * forward[1])
                for side, along in ((-half_width, self.vehicle_front_cm),
                                    (half_width, self.vehicle_front_cm),
                                    (half_width, -self.localization_from_rear_cm),
                                    (-half_width, -self.localization_from_rear_cm))]

    @property
    def acceleration_time(self):
        return self.acceleration_time_for(1)

    def acceleration_time_for(self, cells):
        return min(self.speed_cm_s / self.acceleration_cm_s2,
                   math.sqrt(self.cell_cm * cells / self.acceleration_cm_s2))

    @property
    def move_seconds(self):
        return self.move_seconds_for(1)

    def move_seconds_for(self, cells):
        t = self.acceleration_time_for(cells)
        peak = self.acceleration_cm_s2 * t
        return 2 * t + max(0.0, self.cell_cm * cells - peak * t) / peak

    @property
    def turn_seconds(self):
        return 90.0 / self.turn_deg_s

    @staticmethod
    def ticks(seconds, interval_ms):
        return max(1, math.ceil(seconds * 1000 / interval_ms - 1e-9))

    def command_ticks(self, command, interval_ms):
        seconds = self.move_seconds if command == "F" else self.turn_seconds
        return self.ticks(seconds, interval_ms)

    def move_fraction(self, elapsed_s, cells=1):
        """Distance along a rest-to-rest triangular/trapezoidal velocity profile."""
        duration = self.move_seconds_for(cells)
        length = self.cell_cm * cells
        elapsed = max(0.0, min(elapsed_s, duration))
        ramp = self.acceleration_time_for(cells)
        peak = self.acceleration_cm_s2 * ramp
        if elapsed < ramp:
            distance = 0.5 * self.acceleration_cm_s2 * elapsed ** 2
        elif elapsed <= duration - ramp:
            distance = 0.5 * peak * ramp + peak * (elapsed - ramp)
        else:
            remaining = duration - elapsed
            distance = length - 0.5 * self.acceleration_cm_s2 * remaining ** 2
        return max(0.0, min(1.0, distance / length))


def load_settings(path=SETTINGS_FILE):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return SimulationSettings(**data)
    except (OSError, ValueError, TypeError):
        return SimulationSettings()


def save_settings(settings, path=SETTINGS_FILE):
    target = Path(path)
    temporary = target.with_suffix(".tmp")
    temporary.write_text(json.dumps(asdict(settings), indent=4) + "\n", encoding="utf-8")
    temporary.replace(target)
