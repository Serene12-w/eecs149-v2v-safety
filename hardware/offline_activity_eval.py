"""Evaluate velocity-based pedestrian activity states from a TI replay JSON."""

from __future__ import annotations

import argparse
import csv
from collections import Counter, defaultdict, deque
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from statistics import median

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


@dataclass
class TrackState:
    activity: str = "UNKNOWN"
    candidate_activity: str = "UNKNOWN"
    candidate_since: float = 0.0
    starting_until: float = 0.0
    speeds: deque = field(default_factory=deque)


class ActivityClassifier:
    def __init__(
        self,
        stationary_speed: float = 0.10,
        moving_speed: float = 0.40,
        speed_window: float = 0.30,
        stationary_duration: float = 0.70,
        motion_duration: float = 0.30,
        starting_duration: float = 0.50,
        trend_delta: float = 0.15,
    ) -> None:
        if not 0 < stationary_speed < moving_speed:
            raise ValueError("Expected 0 < stationary_speed < moving_speed")
        if min(speed_window, stationary_duration, motion_duration,
               starting_duration) <= 0 or trend_delta < 0:
            raise ValueError("Invalid activity-classifier timing or trend threshold")
        self.stationary_speed = stationary_speed
        self.moving_speed = moving_speed
        self.speed_window = speed_window
        self.stationary_duration = stationary_duration
        self.motion_duration = motion_duration
        self.starting_duration = starting_duration
        self.trend_delta = trend_delta
        self.states: dict[int, TrackState] = {}

    def update(self, track_id: int, now: float, speed: float) -> tuple[str, str, float]:
        state = self.states.setdefault(track_id, TrackState(candidate_since=now))
        state.speeds.append((now, speed))
        history_duration = max(0.7, 2 * self.speed_window)
        while state.speeds and state.speeds[0][0] < now - history_duration:
            state.speeds.popleft()

        recent = [value for timestamp, value in state.speeds
                  if timestamp >= now - self.speed_window]
        smooth = median(recent)
        desired = (
            "STATIONARY" if smooth <= self.stationary_speed
            else "SLOW_MOVING" if smooth <= self.moving_speed
            else "MOVING"
        )

        if desired != state.candidate_activity:
            state.candidate_activity = desired
            state.candidate_since = now

        if state.activity == "STARTING":
            if now >= state.starting_until:
                state.activity = desired
        elif desired != state.activity:
            delay = (self.stationary_duration if desired == "STATIONARY"
                     else self.motion_duration)
            if now - state.candidate_since >= delay:
                was_stationary = state.activity == "STATIONARY"
                state.activity = "STARTING" if was_stationary else desired
                if was_stationary:
                    state.starting_until = now + self.starting_duration

        older = [value for timestamp, value in state.speeds
                 if now - 2 * self.speed_window <= timestamp < now - self.speed_window]
        if not older:
            trend = "UNKNOWN"
        else:
            delta = smooth - median(older)
            trend = (
                "ACCELERATING" if delta > self.trend_delta
                else "DECELERATING" if delta < -self.trend_delta
                else "STEADY"
            )
        return state.activity, trend, smooth


def replay_times_seconds(frames: list[dict]) -> list[float]:
    timestamps = [float(frame["timestamp"]) for frame in frames]
    positive_steps = [b - a for a, b in zip(timestamps, timestamps[1:]) if b > a]
    scale = 0.001 if positive_steps and median(positive_steps) > 1.0 else 1.0
    start = timestamps[0]
    return [(timestamp - start) * scale for timestamp in timestamps]


def _valid_tracks(frame_data: dict) -> list[list]:
    return [track for track in (frame_data.get("trackData") or [])
            if isinstance(track, list) and len(track) >= 10]


def evaluate(args: argparse.Namespace) -> tuple[list[dict], int]:
    with args.input.open(encoding="utf-8") as replay_file:
        replay = json.load(replay_file)
    if not isinstance(replay, dict) or not isinstance(replay.get("data"), list):
        raise ValueError("Expected a TI replay object containing a data list")

    frames = replay["data"]
    if not frames:
        raise ValueError("Replay contains no frames")
    times = replay_times_seconds(frames)
    track_counts: Counter = Counter()
    for frame in frames:
        for track in _valid_tracks(frame.get("frameData", {})):
            track_counts[int(track[0])] += 1
    if not track_counts:
        raise ValueError("Replay contains no usable target tracks")
    selected_track = args.track_id
    if selected_track is None:
        selected_track = track_counts.most_common(1)[0][0]
    if selected_track not in track_counts:
        raise ValueError(f"Track {selected_track} does not occur in this replay")

    classifier = ActivityClassifier(
        stationary_speed=args.stationary_speed,
        moving_speed=args.moving_speed,
        speed_window=args.speed_window,
        stationary_duration=args.stationary_duration,
        motion_duration=args.motion_duration,
        starting_duration=args.starting_duration,
        trend_delta=args.trend_delta,
    )

    rows: list[dict] = []
    for now, frame in zip(times, frames):
        frame_data = frame.get("frameData", {})
        frame_number = int(frame_data.get("frameNum", -1))
        matching = next((track for track in _valid_tracks(frame_data)
                         if int(track[0]) == selected_track), None)
        if matching is None:
            rows.append({
                "frame": frame_number,
                "time_s": now,
                "track_id": selected_track,
                "tracking_state": "MISSING",
                "x_m": None,
                "y_m": None,
                "z_m": None,
                "vx_mps": None,
                "vy_mps": None,
                "vz_mps": None,
                "raw_speed_mps": None,
                "smoothed_speed_mps": None,
                "activity_state": "UNKNOWN",
                "speed_change": "UNKNOWN",
            })
            continue

        x, y, z = map(float, matching[1:4])
        vx, vy, vz = map(float, matching[4:7])
        speed = math.hypot(vx, vy)
        activity, trend, smooth = classifier.update(selected_track, now, speed)
        rows.append({
            "frame": frame_number,
            "time_s": now,
            "track_id": selected_track,
            "tracking_state": "OBSERVED",
            "x_m": x,
            "y_m": y,
            "z_m": z,
            "vx_mps": vx,
            "vy_mps": vy,
            "vz_mps": vz,
            "raw_speed_mps": speed,
            "smoothed_speed_mps": smooth,
            "activity_state": activity,
            "speed_change": trend,
        })
    return rows, selected_track


def write_csv(rows: list[dict], output_path: Path) -> None:
    with output_path.open("w", newline="", encoding="utf-8") as output_file:
        writer = csv.DictWriter(output_file, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def plot_track(rows: list[dict], track_id: int, args: argparse.Namespace,
               output_path: Path) -> None:
    selected = [row for row in rows if row["track_id"] == track_id]
    activity_order = ["UNKNOWN", "STATIONARY", "STARTING", "SLOW_MOVING", "MOVING"]
    trend_order = ["UNKNOWN", "DECELERATING", "STEADY", "ACCELERATING"]
    activity_code = {name: index for index, name in enumerate(activity_order)}
    trend_code = {name: index for index, name in enumerate(trend_order)}

    times = [row["time_s"] for row in selected]
    raw = [math.nan if row["raw_speed_mps"] is None else row["raw_speed_mps"]
           for row in selected]
    smooth = [math.nan if row["smoothed_speed_mps"] is None
              else row["smoothed_speed_mps"] for row in selected]
    activities = [activity_code[row["activity_state"]] for row in selected]
    trends = [trend_code[row["speed_change"]] for row in selected]

    figure, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True,
                                gridspec_kw={"height_ratios": [3, 1, 1]})
    axes[0].plot(times, raw, color="0.65", linewidth=1, label="Raw planar speed")
    axes[0].plot(times, smooth, color="tab:blue", linewidth=2,
                 label="Median-smoothed speed")
    axes[0].axhline(args.stationary_speed, color="tab:orange", linestyle="--",
                    label=f"Stationary threshold ({args.stationary_speed:.2f} m/s)")
    axes[0].axhline(args.moving_speed, color="tab:green", linestyle="--",
                    label=f"Moving threshold ({args.moving_speed:.2f} m/s)")
    axes[0].set_ylabel("Planar speed (m/s)")
    axes[0].grid(alpha=0.3)
    axes[0].legend(loc="upper right")

    axes[1].step(times, activities, where="post", color="tab:purple")
    axes[1].set_yticks(range(len(activity_order)), activity_order)
    axes[1].set_ylabel("Activity")
    axes[1].grid(axis="x", alpha=0.3)

    axes[2].step(times, trends, where="post", color="tab:red")
    axes[2].set_yticks(range(len(trend_order)), trend_order)
    axes[2].set_ylabel("Trend")
    axes[2].set_xlabel("Replay time (s)")
    axes[2].grid(axis="x", alpha=0.3)

    figure.suptitle(f"Velocity-based activity baseline: track {track_id}")
    figure.tight_layout()
    figure.savefig(output_path, dpi=160)
    plt.close(figure)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Evaluate velocity-based activity states in a TI replay")
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path,
                        default=Path("activity_eval_output"))
    parser.add_argument("--track-id", type=int)
    parser.add_argument("--stationary-speed", type=float, default=0.10)
    parser.add_argument("--moving-speed", type=float, default=0.40)
    parser.add_argument("--speed-window", type=float, default=0.30)
    parser.add_argument("--stationary-duration", type=float, default=0.70)
    parser.add_argument("--motion-duration", type=float, default=0.30)
    parser.add_argument("--starting-duration", type=float, default=0.50)
    parser.add_argument("--trend-delta", type=float, default=0.15)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)
    rows, selected_track = evaluate(args)
    csv_path = args.output_dir / "activity_results.csv"
    png_path = args.output_dir / "activity_timeline.png"
    write_csv(rows, csv_path)
    plot_track(rows, selected_track, args, png_path)

    selected = [row for row in rows if row["track_id"] == selected_track]
    observed = sum(row["tracking_state"] == "OBSERVED" for row in selected)
    missing = len(selected) - observed
    print(f"Selected track: {selected_track} "
          f"({observed} observed / {len(selected)} total frames; {missing} missing)")
    print("Activity counts:", dict(Counter(
        row["activity_state"] for row in selected)))
    print("Speed-change counts:", dict(Counter(
        row["speed_change"] for row in selected)))
    print("Saved:", csv_path)
    print("Saved:", png_path)


if __name__ == "__main__":
    main()
