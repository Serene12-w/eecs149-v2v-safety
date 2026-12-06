"""Small stateful filter for TI tracks and their one-frame-delayed point support."""

from collections import deque
from dataclasses import dataclass, field
import math
from statistics import median


@dataclass
class _Track:
    id: int
    history: deque = field(default_factory=lambda: deque(maxlen=10))
    confirmed: bool = False
    position: tuple | None = None
    velocity: tuple = (0.0, 0.0)
    last_supported: float | None = None
    last_seen: float = 0.0
    activity: str = "UNKNOWN"
    activity_since: float = 0.0
    candidate_activity: str = "UNKNOWN"
    candidate_since: float = 0.0
    starting_until: float = 0.0
    speeds: deque = field(default_factory=deque)
    exit_since: float | None = None


class RadarProcessor:
    def __init__(self, radar_x, radar_y, heading_deg, roi,
                 sensor_height=0.0, azimuth_tilt_deg=0.0, elevation_tilt_deg=0.0,
                 stationary_speed=0.10, moving_speed=0.40, speed_window=0.30,
                 stationary_duration=0.70, motion_duration=0.30,
                 starting_duration=0.50, confirm_points=15, gate_m=0.40,
                 trend_delta_mps=0.15, exit_buffer_m=0.15,
                 exit_duration=0.30, coast_duration=1.0, predict_duration=0.50,
                 max_frame_gap=0.25):
        parameters = (radar_x, radar_y, heading_deg, *roi, sensor_height,
                      azimuth_tilt_deg, elevation_tilt_deg, stationary_speed,
                      moving_speed, speed_window, stationary_duration,
                      motion_duration, starting_duration, gate_m, trend_delta_mps,
                      exit_buffer_m, exit_duration, coast_duration,
                      predict_duration, max_frame_gap)
        if not all(math.isfinite(value) for value in parameters):
            raise ValueError("Nonfinite calibration or filter parameter")
        if roi[0] >= roi[1] or roi[2] >= roi[3]:
            raise ValueError("Invalid experiment region")
        if not 0 < stationary_speed < moving_speed:
            raise ValueError("Invalid speed thresholds")
        if confirm_points < 1 or any(v <= 0 for v in
                (speed_window, stationary_duration, motion_duration,
                 starting_duration, gate_m, exit_duration, coast_duration,
                 predict_duration, max_frame_gap)) or any(v < 0 for v in
                (trend_delta_mps, exit_buffer_m)):
            raise ValueError("Invalid filter thresholds")
        self.radar_x, self.radar_y = radar_x, radar_y
        self.heading = math.radians(heading_deg)
        self.azimuth_tilt = math.radians(azimuth_tilt_deg)
        self.elevation_tilt = math.radians(elevation_tilt_deg)
        self.sensor_height = sensor_height
        self.roi = roi
        self.stationary_speed, self.moving_speed = stationary_speed, moving_speed
        self.speed_window = speed_window
        self.stationary_duration = stationary_duration
        self.motion_duration = motion_duration
        self.starting_duration = starting_duration
        self.confirm_points = confirm_points
        self.trend_delta_mps = trend_delta_mps
        self.gate_m, self.exit_buffer_m = gate_m, exit_buffer_m
        self.exit_duration, self.coast_duration = exit_duration, coast_duration
        self.predict_duration = predict_duration
        self.max_frame_gap = max_frame_gap
        self.states = {}
        self.previous_points = None
        self.previous_frame = None
        self.previous_time = None
        self.sensor_epoch = 0

    def _rotate(self, x, y, z):
        ca, sa = math.cos(self.azimuth_tilt), math.sin(self.azimuth_tilt)
        ce, se = math.cos(self.elevation_tilt), math.sin(self.elevation_tilt)
        horizontal_x = ca*x + ce*sa*y + se*sa*z
        horizontal_y = -sa*x + ce*ca*y + se*ca*z
        horizontal_z = -se*y + ce*z
        ch, sh = math.cos(self.heading), math.sin(self.heading)
        return (self.radar_x + sh*horizontal_x + ch*horizontal_y,
                self.radar_y - ch*horizontal_x + sh*horizontal_y,
                self.sensor_height + horizontal_z)

    def to_world(self, track):
        x, y, z = self._rotate(track["x_m"], track["y_m"], track["z_m"])
        vx, vy, vz = self._rotate(track["vx_mps"], track["vy_mps"], track["vz_mps"])
        return {"id": track["id"], "x_m": x, "y_m": y, "z_m": z,
                "vx_mps": vx-self.radar_x, "vy_mps": vy-self.radar_y,
                "vz_mps": vz-self.sensor_height}

    def _inside(self, x, y):
        xmin, xmax, ymin, ymax = self.roi
