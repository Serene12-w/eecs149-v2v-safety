"""Optional experimental MARS pose inference for Vehicle A visualization.

The worker keeps only the newest associated point cloud and batches up to two
tracked people into one model call.  Pose inference must never delay the
radar/UDP safety path, and its output is not sent to Vehicle B.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path
from queue import Empty, Full, Queue
import threading
import time

import numpy as np


MARS_CONNECTIONS = [
    (0, 1), (1, 18), (18, 2), (2, 3),
    (18, 4), (4, 5), (5, 6),
    (18, 7), (7, 8), (8, 9),
    (0, 10), (10, 11), (11, 12), (12, 13),
    (0, 14), (14, 15), (15, 16), (16, 17),
]

# Calibration measured from replay_merged_1_387.json.
SOURCE_SNR_LOG_MEAN = 3.7266614437
SOURCE_SNR_LOG_STD = 1.1308714151


class MarsFeatureAdapter:
    """Convert one associated raw IWR6843 cloud to MARS shape (8, 8, 5)."""

    def __init__(self, min_points=10, max_points=64):
        if max_points != 64 or min_points < 1:
            raise ValueError("MARS requires 64 slots and a positive point threshold")
        self.min_points = int(min_points)
        self.max_points = int(max_points)

    def select(self, point_cloud, track_indexes, track_id=0):
        """Return finite five-channel points associated with one TI track."""

        points = np.asarray(point_cloud, dtype=np.float32)
        indexes = np.asarray(track_indexes).reshape(-1)
        if points.size == 0 or indexes.size == 0:
            return np.empty((0, 5), dtype=np.float32)
        if points.ndim != 2 or points.shape[1] not in (4, 5):
            raise ValueError("Radar points must be [x,y,z,snr] or [x,y,z,doppler,snr]")

        count = min(len(points), len(indexes))
        points = points[:count]
        indexes = indexes[:count]
        points = points[indexes.astype(np.int64) == int(track_id)]
        points = points[np.all(np.isfinite(points), axis=1)]

        # Older tests/replays may omit per-point Doppler.  Keep compatibility,
        # but live TLV 1020 decoding supplies the preferred five channels.
        if points.shape[1] == 4:
            points = np.column_stack((points[:, :3], np.zeros(len(points)), points[:, 3]))
        return points[:, :5].astype(np.float32, copy=False)

    def pack(self, points):
        """Normalize and pack already-associated points into MARS shape."""

        points = np.asarray(points, dtype=np.float32)
        if points.size == 0:
            return None
        if points.ndim != 2 or points.shape[1] != 5:
            raise ValueError("Associated radar points must have five channels")
        points = points[np.all(np.isfinite(points), axis=1)]
        if len(points) < self.min_points:
            return None

        frame = points[:, :5].copy()
        frame[:, 4] = (
            np.log1p(np.maximum(frame[:, 4], 0.0)) - SOURCE_SNR_LOG_MEAN
        ) / SOURCE_SNR_LOG_STD

        # Match the recovered offline preprocessing exactly.
        frame = frame[:self.max_points]
        order = np.lexsort((frame[:, 2], frame[:, 1], frame[:, 0]))
        frame = frame[order]
        padded = np.zeros((self.max_points, 5), dtype=np.float32)
        padded[:len(frame)] = frame
        return padded.reshape(8, 8, 5)

    def convert(self, point_cloud, track_indexes, track_id=0):
        return self.pack(self.select(point_cloud, track_indexes, track_id))


def pose_matches_association(pose, frame_num, track_indexes, track_id=0,
                             min_points=10, max_frame_lag=2):
    """Only display a pose backed by enough points from a recent associated frame."""
    if pose is None or frame_num is None or track_indexes is None:
        return False
    try:
        lag = (int(frame_num) - int(pose["frame_num"])) & 0xFFFFFFFF
        indexes = np.asarray(track_indexes).reshape(-1)
        support = int(np.count_nonzero(indexes.astype(np.int64) == int(track_id)))
    except (KeyError, TypeError, ValueError, OverflowError):
        return False
    return 0 <= lag <= max_frame_lag and support >= min_points


def prediction_to_joints(prediction):
    prediction = np.asarray(prediction, dtype=np.float32).reshape(-1)
    if prediction.size != 57:
        raise ValueError(f"Expected 57 MARS outputs, got {prediction.size}")
    return np.column_stack((prediction[:19], prediction[19:38], prediction[38:57]))


def validate_pose(joints):
    """Reject obvious cross-radar failures without claiming pose accuracy."""

    joints = np.asarray(joints, dtype=np.float32)
    if joints.shape != (19, 3) or not np.all(np.isfinite(joints)):
        return False, "nonfinite"
    lengths = [np.linalg.norm(joints[a] - joints[b]) for a, b in MARS_CONNECTIONS]
    if max(lengths, default=0.0) > 1.20:
        return False, "implausible bone length"
    spans = np.ptp(joints, axis=0)
    if spans[0] > 2.5 or spans[1] > 2.0 or spans[2] > 3.0:
        return False, "implausible body span"
    return True, "ok"


class MarsPoseProcessor:
    """Synchronous processor separated from the worker for unit testing."""

    def __init__(self, model, smooth_window=5, adapter=None,
                 accumulation_frames=3, hold_seconds=0.30,
                 jump_threshold_m=0.60):
        if smooth_window < 1 or accumulation_frames < 1:
            raise ValueError("smoothing and accumulation windows must be positive")
        if hold_seconds < 0 or jump_threshold_m <= 0:
            raise ValueError("hold time must be nonnegative and jump threshold positive")
        self.model = model
        self.adapter = adapter or MarsFeatureAdapter()
        self.smooth_window = int(smooth_window)
        self.accumulation_frames = int(accumulation_frames)
        self.hold_seconds = float(hold_seconds)
        self.jump_threshold_m = float(jump_threshold_m)
        # Each TI track needs an independent temporal filter.  Sharing one
        # history would blend two people's joints whenever both are visible.
        self.histories = {}
        self.point_histories = {}
        self.pose_states = {}

    @staticmethod
    def _invalid(frame_num, track_id, reason):
        return {"frame_num": frame_num, "track_id": int(track_id),
                "valid": False, "reason": reason, "joints": None,
                "held": False, "inference_ms": None,
                "completed_at": time.monotonic()}

    @staticmethod
    def _center(track_centers, track_id):
        value = track_centers.get(track_id)
        if value is None:
            return None
        center = np.asarray(value, dtype=np.float32).reshape(-1)
        if center.size < 3 or not np.all(np.isfinite(center[:3])):
            return None
        return center[:3]

    def _feature(self, frame_num, point_cloud, track_indexes, track_id, center):
        current = self.adapter.select(point_cloud, track_indexes, track_id)
        if not len(current):
            return None
        history = self.point_histories.setdefault(
            track_id, deque(maxlen=self.accumulation_frames))
        if history and frame_num <= history[-1][0]:
            history.clear()
        history.append((frame_num, current.copy(),
                        None if center is None else center.copy()))

        aligned = []
        for old_frame, old_points, old_center in reversed(history):
            if not 0 <= frame_num-old_frame < self.accumulation_frames:
                continue
            points = old_points.copy()
            if center is not None and old_center is not None:
                # Motion-compensate historical returns before accumulation.
                points[:, :3] += center-old_center
            aligned.append(points)
        return self.adapter.pack(np.concatenate(aligned)) if aligned else None

    @staticmethod
    def _anchor(joints, center):
        joints = np.asarray(joints, dtype=np.float32).copy()
        if center is not None:
            # TI tracking is more reliable for global horizontal position;
            # MARS remains responsible for the relative body shape and height.
            joints[:, :2] += center[:2]-joints[0, :2]
        return joints

    @staticmethod
    def _move_state_to_center(state, center):
        joints = state["joints"].copy()
        old_center = state.get("center")
        if center is not None and old_center is not None:
            joints[:, :2] += center[:2]-old_center[:2]
        return joints

    def _held_or_invalid(self, frame_num, track_id, reason, center,
                         inference_ms=None):
        now = time.monotonic()
        state = self.pose_states.get(track_id)
        if state is not None and now-state["accepted_at"] <= self.hold_seconds:
            return {"frame_num": frame_num, "track_id": track_id,
                    "valid": True, "reason": reason,
                    "joints": self._move_state_to_center(state, center),
                    "held": True, "inference_ms": inference_ms,
                    "completed_at": now}
        result = self._invalid(frame_num, track_id, reason)
        result["inference_ms"] = inference_ms
        return result

    def process_many(self, frame_num, point_cloud, track_indexes, track_ids,
                     track_centers=None):
        """Run one batched prediction for the requested TI track IDs."""

        track_ids = list(dict.fromkeys(int(track_id) for track_id in track_ids))
        track_centers = track_centers or {}
        active = set(track_ids)
        self.histories = {track_id: history
                          for track_id, history in self.histories.items()
                          if track_id in active}
        self.point_histories = {track_id: history
                                for track_id, history in self.point_histories.items()
                                if track_id in active}
        self.pose_states = {track_id: state
                            for track_id, state in self.pose_states.items()
                            if track_id in active}

        results = {}
        features = []
        feature_ids = []
        centers = {}
        for track_id in track_ids:
            center = self._center(track_centers, track_id)
            centers[track_id] = center
            feature = self._feature(
                frame_num, point_cloud, track_indexes, track_id, center)
            if feature is None:
                results[track_id] = self._held_or_invalid(
                    frame_num, track_id, "holding after insufficient associated points",
                    center)
            else:
                features.append(feature)
                feature_ids.append(track_id)

        if features:
            started = time.perf_counter()
            predictions = np.asarray(
                self.model.predict(np.stack(features), verbose=0),
                dtype=np.float32,
            )
            inference_ms = (time.perf_counter() - started) * 1000.0
            if predictions.shape != (len(feature_ids), 57):
                raise ValueError(
                    f"Expected MARS batch shape {(len(feature_ids), 57)}, "
                    f"got {predictions.shape}"
                )

            completed_at = time.monotonic()
            for track_id, prediction in zip(feature_ids, predictions):
                history = self.histories.setdefault(
                    track_id, deque(maxlen=self.smooth_window))
                history.append(prediction)
                joints = prediction_to_joints(
                    np.median(np.stack(history), axis=0))
                joints = self._anchor(joints, centers[track_id])
                valid, reason = validate_pose(joints)
                if not valid:
                    results[track_id] = self._held_or_invalid(
                        frame_num, track_id, f"holding after {reason}",
                        centers[track_id], inference_ms)
                    continue

                state = self.pose_states.get(track_id)
                if state is not None:
                    previous = self._move_state_to_center(
                        state, centers[track_id])
                    current_relative = joints-joints[0]
                    previous_relative = previous-previous[0]
                    jump = float(np.max(np.linalg.norm(
                        current_relative-previous_relative, axis=1)))
                    if (jump > self.jump_threshold_m and
                            completed_at-state["accepted_at"] <= self.hold_seconds):
                        results[track_id] = self._held_or_invalid(
                            frame_num, track_id,
                            f"holding after {jump:.2f} m joint jump",
                            centers[track_id], inference_ms)
                        continue

                self.pose_states[track_id] = {
                    "joints": joints.copy(),
                    "center": (None if centers[track_id] is None
                               else centers[track_id].copy()),
                    "accepted_at": completed_at,
                }
                results[track_id] = {
                    "frame_num": frame_num,
                    "track_id": track_id,
                    "valid": valid,
                    "reason": reason,
                    "joints": joints,
                    "held": False,
                    # This is the latency of the shared batch, not a sum of
                    # two independent model calls.
                    "inference_ms": inference_ms,
                    "completed_at": completed_at,
                }

        return [results[track_id] for track_id in track_ids]

    def process(self, frame_num, point_cloud, track_indexes, track_id=0,
                track_center=None):
        centers = {} if track_center is None else {int(track_id): track_center}
        return self.process_many(
            frame_num, point_cloud, track_indexes, [track_id], centers)[0]


class MarsPoseWorker:
    """Background latest-frame worker; old queued frames are dropped."""

    def __init__(self, model_path, smooth_window=5, accumulation_frames=3,
                 hold_seconds=0.30, jump_threshold_m=0.60,
                 session=lambda: True):
        self.model_path = model_path
        self.smooth_window = smooth_window
        self.accumulation_frames = accumulation_frames
        self.hold_seconds = hold_seconds
        self.jump_threshold_m = jump_threshold_m
        self.session = session
        self.status = "Waiting for points"
        self.queue = Queue(maxsize=1)
        self.lock = threading.Lock()
        self.results = []
        self.result_session = None
        self.active_ids = ()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="mars-pose", daemon=True)
        self.thread.start()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def submit(self, frame_num, point_cloud, track_indexes, track_ids=(0,),
               track_centers=None, token=True):
        if isinstance(track_ids, (int, np.integer)):
            track_ids = (int(track_ids),)
        track_ids = tuple(dict.fromkeys(int(track_id) for track_id in track_ids))
        with self.lock:
            self.active_ids = track_ids
            if not track_ids:
                self.results = []
                self.result_session = token
        centers = dict(track_centers or {})
        item = (frame_num, point_cloud, track_indexes, track_ids, centers)
        try:
            self.queue.put_nowait((token, item))
        except Full:
            try:
                self.queue.get_nowait()
            except Empty:
                pass
            self.queue.put_nowait((token, item))

    def latest(self, token=True):
        with self.lock:
            if self.result_session is not token:
                return []
            copied = []
            for source in self.results:
                result = dict(source)
                if result.get("joints") is not None:
                    result["joints"] = source["joints"].copy()
                copied.append(result)
            return copied

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2.0)

    def _run(self):
        processor = None
        previous = None
        while not self.stop.is_set():
            try:
                token, item = self.queue.get(timeout=0.1)
            except Empty:
                continue
            if token is not self.session():
                continue
            if processor is None:
                if previous is token:
                    continue
                self.status = "MARS loading"
                try:
                    from tensorflow.keras.models import load_model
                    model = load_model(str(Path(self.model_path)), compile=False)
                    processor = MarsPoseProcessor(
                        model,
                        smooth_window=self.smooth_window,
                        accumulation_frames=self.accumulation_frames,
                        hold_seconds=self.hold_seconds,
                        jump_threshold_m=self.jump_threshold_m,
                    )
                    self.status = None
                except Exception as exc:
                    previous = token
                    self.status = "MARS unavailable"
                    print(f"MARS overlay disabled: {exc}", flush=True)
                continue  # The input queued before model loading is stale.
            if token is not previous:
                processor.histories.clear()
                processor.point_histories.clear()
                processor.pose_states.clear()
                previous = token
            try:
                frame_num, cloud, indexes, track_ids, centers = item
                results = processor.process_many(
                    frame_num, cloud, indexes, track_ids, centers)
            except Exception as exc:  # Visualization failure cannot stop radar.
                frame_num, _, _, track_ids, _ = item
                results = [processor._invalid(
                    frame_num, track_id, f"inference error: {exc}")
                    for track_id in track_ids]
            if token is not self.session():
                continue
            with self.lock:
                # An in-flight batch may complete after a person disappeared.
                # Keep useful one-frame-old results for still-active IDs, but
                # never resurrect a track absent from the newest radar frame.
                active = set(self.active_ids)
                self.results = [result for result in results
                                if result["track_id"] in active]
                self.result_session = token
