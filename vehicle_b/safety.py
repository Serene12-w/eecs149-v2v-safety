"""Original region/activity speed policy plus independent world-pose telemetry."""

from dataclasses import dataclass
import math
import json

if __package__:
    from .pi_ros_bridge import accept_packet
else:
    from pi_ros_bridge import accept_packet


@dataclass(frozen=True)
class SafetyConfig:
    normal_speed: float = 0.30
    slow_speed: float = 0.15
    stop_line_x: float = 1.50
    stop_tolerance: float = 0.05
    goal_x: float = 2.50
    data_timeout: float = 0.50

    def __post_init__(self):
        if (not all(math.isfinite(v) and v > 0 for v in vars(self).values()) or
                self.slow_speed > self.normal_speed or self.stop_line_x >= self.goal_x):
            raise ValueError("Invalid controller parameters")


class OdometryFrame:
    def __init__(self):
        self.origin = None
        self.pose = None
        self.world_velocity = (0.0, 0.0)
        self.body_velocity = (0.0, 0.0, 0.0)

    def update(self, x, y, yaw, vx, vy, wz):
        if not all(math.isfinite(v) for v in (x, y, yaw, vx, vy, wz)):
            raise ValueError("Nonfinite odometry")
        if self.origin is None:
            self.origin = (x, y, yaw)
        ox, oy, heading = self.origin
        c, s = math.cos(heading), math.sin(heading)
        angle = math.atan2(math.sin(yaw-heading), math.cos(yaw-heading))
        self.pose = {"x": c*(x-ox)+s*(y-oy), "y": -s*(x-ox)+c*(y-oy),
                     "yaw_deg": math.degrees(angle)}
        ca, sa = math.cos(angle), math.sin(angle)
        self.world_velocity = (ca*vx-sa*vy, sa*vx+ca*vy)
        self.body_velocity = (vx, vy, wz)
        return self.pose


class VehicleSafetyController:
    def __init__(self, config=SafetyConfig()):
        self.cfg, self.frame = config, OdometryFrame()
        self.pose = None
        self.bot_x = 0.0  # Original controller coordinate: raw /odom position.x.
        self.odom_time = self.radar_time = None
        self.previous = self.packet = None
        self.tracks = []

    def update_odometry(self, x, y, yaw, vx, vy, wz, now):
        self.pose = self.frame.update(x, y, yaw, vx, vy, wz)
        self.bot_x, self.odom_time = x, now

    def update_tracks(self, packet, now):
        packet, previous = accept_packet(json.dumps(packet, allow_nan=False).encode(), self.previous)
        self.previous, self.packet = previous, packet
        self.radar_time, self.tracks = now, packet["tracks"]

    @staticmethod
    def is_valid_pedestrian(track):
        pos = track.get("pos")
        if pos is None or len(pos) != 2:
            return False
        tracking = track.get("tracking", "LOST")
        presence = track.get("confidence", {}).get("presence", "tentative")
        if tracking in ("LOST", "EXITED"):
            return False
        if presence == "tentative" and tracking != "OBSERVED":
            return False
        return True

    def _decision(self, now):
        # Same priorities, open boundaries, self filter and speeds as the original controller.
        if self.radar_time is None or now-self.radar_time > self.cfg.data_timeout:
            return "STOP", "HIGH", "RADAR_STALE", 0.0
        if self.bot_x >= self.cfg.goal_x:
            return "STOP", "LOW", "GOAL_REACHED", 0.0
        occupied = urgent = False
        for track in self.tracks:
            if not self.is_valid_pedestrian(track):
                continue
            wx, wy = track["pos"]
            if abs(wx-self.bot_x) < .35 and abs(wy) < .35:
                continue
            if 1.50 < wx < 2.40 and abs(wy) < .75:
                occupied = True
                if track.get("speed_change") == "ACCELERATING" or track.get("activity") == "STARTING":
                    urgent = True
        if urgent:
            return "STOP", "HIGH", "PEDESTRIAN_STARTING_OR_ACCELERATING", 0.0
        if occupied:
            distance = self.cfg.stop_line_x-self.bot_x
            speed = min(self.cfg.slow_speed, .4*distance) if distance > self.cfg.stop_tolerance else 0.0
            return ("SLOW" if speed > 0 else "STOP", "MEDIUM",
                    "CROSSWALK_OCCUPIED" if speed > 0 else "YIELD_AT_STOP_LINE", speed)
        return "NORMAL", "LOW", "CLEAR", self.cfg.normal_speed

    def step(self, now):
        state, risk, reason, speed = self._decision(now)
        pose = self.pose or {"x": 0., "y": 0., "yaw_deg": 0.}
        vx, vy, wz = self.frame.body_velocity
        wvx, wvy = self.frame.world_velocity
        valid = (self.pose is not None and now-self.odom_time <= self.cfg.data_timeout and
                 self.radar_time is not None and now-self.radar_time <= self.cfg.data_timeout and
                 self.packet["association_valid"])
        return {"version": 2, "source": "kobuki_pi", "frame_id": "world_b_start",
                "state": state, "risk": risk, "reason": reason,
                "decision_policy": "ORIGINAL_REGION_ACTIVITY", "data_valid": bool(valid),
                "pose_valid": self.pose is not None, "control_frame": "odom",
                "control_x_m": self.bot_x,
                "pose": {k: round(v, 4) for k, v in pose.items()},
                "distance_m": round(pose["x"], 4),
                "remaining_m": round(max(0, self.cfg.goal_x-self.bot_x), 4),
                "velocity": {"cmd_vx": speed, "cmd_wz": 0.,
                             "actual_vx": vx, "actual_vy": vy, "actual_wz": wz,
                             "world_vx": wvx, "world_vy": wvy},
                "odom_age_ms": None if self.odom_time is None else round((now-self.odom_time)*1000),
                "radar_age_ms": None if self.radar_time is None else round((now-self.radar_time)*1000),
                "conflict": {"track_id": None, "min_distance_m": None, "closest_time_s": None}}
