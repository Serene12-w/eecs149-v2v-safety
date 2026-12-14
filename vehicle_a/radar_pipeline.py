"""Small stateful filter for TI tracks and their one-frame-delayed point support."""

from __future__ import annotations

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

    def mounted_xyz(self, x, y, z):
        """TI display axes after sensorPosition tilt and height, before world yaw."""
        ca, sa = math.cos(self.azimuth_tilt), math.sin(self.azimuth_tilt)
        ce, se = math.cos(self.elevation_tilt), math.sin(self.elevation_tilt)
        horizontal_x = ca*x + ce*sa*y + se*sa*z
        horizontal_y = -sa*x + ce*ca*y + se*ca*z
        horizontal_z = -se*y + ce*z
        return horizontal_x, horizontal_y, self.sensor_height + horizontal_z

    def _rotate(self, x, y, z):
        horizontal_x, horizontal_y, height = self.mounted_xyz(x, y, z)
        ch, sh = math.cos(self.heading), math.sin(self.heading)
        return (self.radar_x + sh*horizontal_x + ch*horizontal_y,
                self.radar_y - ch*horizontal_x + sh*horizontal_y,
                height)

    def to_world(self, track):
        x, y, z = self._rotate(track["x_m"], track["y_m"], track["z_m"])
        vx, vy, vz = self._rotate(track["vx_mps"], track["vy_mps"], track["vz_mps"])
        return {"id": track["id"], "x_m": x, "y_m": y, "z_m": z,
                "vx_mps": vx-self.radar_x, "vy_mps": vy-self.radar_y,
                "vz_mps": vz-self.sensor_height}

    def _inside(self, x, y):
        xmin, xmax, ymin, ymax = self.roi
        return xmin <= x <= xmax and ymin <= y <= ymax

    def _outside_buffer_and_moving(self, x, y, vx, vy):
        xmin, xmax, ymin, ymax = self.roi
        b = self.exit_buffer_m
        return ((x < xmin-b and vx < 0) or (x > xmax+b and vx > 0) or
                (y < ymin-b and vy < 0) or (y > ymax+b and vy > 0))

    def _activity(self, state, now, velocity):
        if (state.speeds and self.previous_time is not None and
                state.speeds[-1][0] < self.previous_time):
            # Duration thresholds require an uninterrupted run of observations.
            state.speeds.clear()
            state.candidate_activity = "UNKNOWN"
            state.candidate_since = now
        speed = math.hypot(*velocity)
        state.speeds.append((now, speed))
        while state.speeds and state.speeds[0][0] < now-max(0.7, 2*self.speed_window):
            state.speeds.popleft()
        smooth = median(s for t, s in state.speeds if t >= now-self.speed_window)
        desired = ("STATIONARY" if smooth <= self.stationary_speed else
                   "SLOW_MOVING" if smooth <= self.moving_speed else "MOVING")
        if desired != state.candidate_activity:
            state.candidate_activity, state.candidate_since = desired, now
        delay = self.stationary_duration if desired == "STATIONARY" else self.motion_duration
        if state.activity == "STARTING":
            if now >= state.starting_until:
                state.activity = desired if now-state.candidate_since >= delay else "UNKNOWN"
                state.activity_since = now
        elif desired != state.activity:
            if now-state.candidate_since >= delay:
                state.activity = "STARTING" if state.activity == "STATIONARY" else desired
                state.activity_since = now
                if state.activity == "STARTING":
                    state.starting_until = now+self.starting_duration
        older = [s for t, s in state.speeds
                 if now-2*self.speed_window <= t < now-self.speed_window]
        if not older:
            trend = "UNKNOWN"
        else:
            delta = smooth-median(older)
            trend = ("ACCELERATING" if delta > self.trend_delta_mps else
                     "DECELERATING" if delta < -self.trend_delta_mps else "STEADY")
        return state.activity, trend, smooth

    def _output(self, state, now, status, support, snr, current=None,
                speed_change="UNKNOWN", speed_smooth=None, consistent=True):
        age = None if state.last_supported is None else max(0.0, now-state.last_supported)
        if status == "TENTATIVE" and state.position is None and current is not None:
            pos = (current["x_m"], current["y_m"])
            vel = (current["vx_mps"], current["vy_mps"])
        else:
            pos, vel = state.position, state.velocity
        source = ("observed" if status == "OBSERVED" or
                  (status == "TENTATIVE" and support and consistent) else
                  "weak" if status == "WEAK" else "held")
        if status == "AMBIGUOUS" and support and consistent and current is not None:
            source = "observed" if support >= self.confirm_points else "weak"
        if age is not None and age > 0 and status in ("COASTING", "LOST", "AMBIGUOUS") and pos is not None:
            horizon = min(age, self.predict_duration) if math.hypot(*vel) > self.stationary_speed else 0.0
            pos = (pos[0]+vel[0]*horizon, pos[1]+vel[1]*horizon)
            source = "predicted" if horizon else "held"
        uncertainty = None if age is None else round(
            self.gate_m+max(0.0, age-self.predict_duration)*max(0.2, math.hypot(*vel)), 3)
        confidence = {
            "presence": "confirmed" if state.confirmed and status in ("OBSERVED", "WEAK")
                        else "uncertain" if state.confirmed else "tentative",
            "support": "unavailable" if support is None else
                       "inconsistent" if support > 0 and not consistent else
                       "strong" if support >= self.confirm_points else
                       "weak" if support > 0 else "none",
            "identity": "ambiguous" if status == "AMBIGUOUS" else "stable" if state.confirmed else "unverified",
        }
        return {"id": state.id, "pos": None if pos is None else [round(v, 3) for v in pos],
                "vel": [round(v, 3) for v in vel], "speed_mps": speed_smooth,
                "activity_state": state.activity if status in ("OBSERVED", "WEAK") or
                                  (status == "TENTATIVE" and support and consistent) else "UNKNOWN",
                "last_activity": state.activity, "speed_change": speed_change,
                "tracking_state": status, "confidence": confidence,
                "support_points": support, "support_snr_db": snr,
                "observation_age_ms": None if age is None else round(age*1000),
                "uncertainty_radius_m": uncertainty, "position_source": source}

    def process(self, frame_num, tracks, points, indexes, now):
        if (self.previous_frame is not None and frame_num < self.previous_frame and
                not (self.previous_frame == 0xFFFFFFFF and frame_num == 0)):
            self.states.clear()
            self.sensor_epoch += 1
        consecutive = (self.previous_frame is not None and
                       frame_num == (self.previous_frame+1) % (1 << 32) and
                       self.previous_time is not None and
                       0 <= now-self.previous_time <= self.max_frame_gap)
        if not consecutive:
            for state in self.states.values():
                state.history.clear()
        valid = (consecutive and self.previous_points is not None and
                 indexes is not None and len(indexes) == len(self.previous_points))
        groups = {}
        if valid:
            for index, point in zip(indexes, self.previous_points):
                if 0 <= index <= 249:
                    groups.setdefault(index, []).append(point)
        dt = max(0.0, now-self.previous_time) if self.previous_time is not None else 0.0
        centers = {}
        for tid, cloud in groups.items():
            coords = [self._rotate(p[0], p[1], p[2]) for p in cloud]
            centers[tid] = (median(p[0] for p in coords), median(p[1] for p in coords))
        # Use recent predictions at the point-cloud timestamp for identity checks.
        # Old LOST records retain occupancy history in self.states.
        recent_positions = {}
        for tid, state in self.states.items():
            if (not state.confirmed or state.position is None or
                    state.last_supported is None or
                    now-state.last_supported >= self.coast_duration):
                continue
            elapsed = max(0.0, self.previous_time-state.last_supported)
            horizon = min(elapsed, self.predict_duration)
            recent_positions[tid] = (
                state.position[0]+state.velocity[0]*horizon,
                state.position[1]+state.velocity[1]*horizon)
        ambiguous = set()
        for center in centers.values():
            matches = [tid for tid, position in recent_positions.items()
                       if math.dist(center, position) <= self.gate_m]
            if len(matches) > 1:
                ambiguous.update(matches)
        outputs, seen, exited = [], set(), []
        for raw in tracks:
            world = self.to_world(raw)
            tid = world["id"]
            state = self.states.get(tid)
            inside = self._inside(world["x_m"], world["y_m"])
            if state is None:
                if not inside:
                    continue
                state = self.states[tid] = _Track(tid, last_seen=now)
            seen.add(tid)
            state.last_seen = now
            cloud = groups.get(tid, []) if valid else []
            support = len(cloud) if valid else None
            # Live points contain x,y,z,doppler,snr.  Four-value synthetic
            # fixtures remain supported by treating their last value as SNR.
            snr = round(median(p[-1] for p in cloud), 2) if cloud else None
            center = centers.get(tid)
            back = (world["x_m"]-world["vx_mps"]*dt,
                    world["y_m"]-world["vy_mps"]*dt)
            continuous = center is not None and math.dist(center, back) <= self.gate_m
            reacquiring = (state.confirmed and state.last_supported is not None and
                           now-state.last_supported >= self.coast_duration)
            if (state.position is not None and state.last_supported is not None
                    and not reacquiring):
                elapsed = max(0.0, now-state.last_supported)
                predicted = (state.position[0]+state.velocity[0]*min(elapsed, self.predict_duration),
                             state.position[1]+state.velocity[1]*min(elapsed, self.predict_duration))
                continuous = continuous and math.dist(predicted, (world["x_m"], world["y_m"])) <= self.gate_m
            strong = continuous and support is not None and support >= self.confirm_points
            weak = continuous and support is not None and 1 <= support < self.confirm_points
            if reacquiring:
                # Reconfirm locally consistent observations after a long gap.
                # A capped old prediction cannot gate the target indefinitely.
                state.history.append(bool(strong))
                if sum(state.history) < 5:
                    strong, weak = False, False
                else:
                    state.speeds.clear()
                    state.activity = "UNKNOWN"
                    state.activity_since = now
                    state.candidate_activity = "UNKNOWN"
                    state.candidate_since = now
                    state.starting_until = 0.0
                    state.exit_since = None
            elif not state.confirmed:
                state.history.append(bool(strong))
                if sum(state.history) >= 5:
                    state.confirmed = True
            if strong or (weak and state.confirmed):
                state.position = (world["x_m"], world["y_m"])
                state.velocity = (world["vx_mps"], world["vy_mps"])
                state.last_supported = now
                if state.confirmed:
                    state.history.clear()
                if state.confirmed and tid in ambiguous:
                    # Keep supported geometry fresh while identity is uncertain.
                    state.speeds.clear()
                    state.candidate_activity = "UNKNOWN"
                    state.candidate_since = now
                    status, trend, smooth = "AMBIGUOUS", "UNKNOWN", None
                else:
                    activity, trend, smooth = self._activity(state, now, state.velocity)
                    status = "OBSERVED" if strong and state.confirmed else "WEAK" if weak else "TENTATIVE"
            elif state.confirmed and tid in ambiguous:
                status, trend, smooth = "AMBIGUOUS", "UNKNOWN", None
            else:
                status, trend, smooth = ("COASTING" if state.confirmed else "TENTATIVE"), "UNKNOWN", None
            if state.confirmed and self._outside_buffer_and_moving(
                    world["x_m"], world["y_m"], world["vx_mps"], world["vy_mps"]) and (strong or weak):
                if state.exit_since is None:
                    state.exit_since = now
                elif now-state.exit_since >= self.exit_duration:
                    status = "EXITED"
                    exited.append(tid)
            else:
                state.exit_since = None
            if state.confirmed and state.last_supported is not None and now-state.last_supported >= self.coast_duration and status not in ("EXITED", "OBSERVED", "WEAK"):
                status = "LOST"
            outputs.append(self._output(state, now, status, support, snr, world,
                                        trend, smooth, consistent=bool(continuous)))
        for tid, state in list(self.states.items()):
            if tid in seen or tid in exited:
                continue
            state.history.append(False)
            if not state.confirmed:
                if now-state.last_seen >= self.coast_duration:
                    del self.states[tid]
                continue
            age = now-state.last_supported if state.last_supported is not None else float("inf")
            # Retire absent IDs after a short LOST period, including in UDP snapshots.
            if now-state.last_seen >= max(5.0, self.coast_duration + 1.0):
                del self.states[tid]
                continue
            status = "LOST" if age >= self.coast_duration else "AMBIGUOUS" if tid in ambiguous else "COASTING"
            outputs.append(self._output(state, now, status, 0 if valid else None, None))
        for tid in exited:
            del self.states[tid]
        result = {"sensor_epoch": self.sensor_epoch,
                  "association_valid": bool(valid),
                  "association_frame_num": self.previous_frame if valid else None,
                  "cloud_points": None if points is None else len(points),
                  "tracks": outputs}
        self.previous_frame, self.previous_points, self.previous_time = frame_num, points, now
        return result
