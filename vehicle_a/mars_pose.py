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

    def convert(self, point_cloud, track_indexes, track_id=0):
        points = np.asarray(point_cloud, dtype=np.float32)
        indexes = np.asarray(track_indexes).reshape(-1)
        if points.size == 0 or indexes.size == 0:
            return None
        if points.ndim != 2 or points.shape[1] not in (4, 5):
            raise ValueError("Radar points must be [x,y,z,snr] or [x,y,z,doppler,snr]")

        count = min(len(points), len(indexes))
        points = points[:count]
        indexes = indexes[:count]
        points = points[indexes.astype(np.int64) == int(track_id)]
        points = points[np.all(np.isfinite(points), axis=1)]
        if len(points) < self.min_points:
            return None

        # Older tests/replays may omit per-point Doppler.  Keep compatibility,
        # but live TLV 1020 decoding supplies the preferred five channels.
        if points.shape[1] == 4:
            points = np.column_stack((points[:, :3], np.zeros(len(points)), points[:, 3]))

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

    def __init__(self, model, smooth_window=5, adapter=None):
        if smooth_window < 1:
            raise ValueError("smooth_window must be positive")
        self.model = model
        self.adapter = adapter or MarsFeatureAdapter()
        self.smooth_window = int(smooth_window)
        # Each TI track needs an independent temporal filter.  Sharing one
        # history would blend two people's joints whenever both are visible.
        self.histories = {}

    @staticmethod
    def _invalid(frame_num, track_id, reason):
        return {"frame_num": frame_num, "track_id": int(track_id),
                "valid": False, "reason": reason, "joints": None,
                "inference_ms": None, "completed_at": time.monotonic()}

    def process_many(self, frame_num, point_cloud, track_indexes, track_ids):
        """Run one batched prediction for the requested TI track IDs."""

        track_ids = list(dict.fromkeys(int(track_id) for track_id in track_ids))
        active = set(track_ids)
        self.histories = {track_id: history
                          for track_id, history in self.histories.items()
                          if track_id in active}

        results = {}
        features = []
        feature_ids = []
        for track_id in track_ids:
            feature = self.adapter.convert(point_cloud, track_indexes, track_id)
            if feature is None:
                results[track_id] = self._invalid(
                    frame_num, track_id, "insufficient associated points")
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
                valid, reason = validate_pose(joints)
                results[track_id] = {
                    "frame_num": frame_num,
                    "track_id": track_id,
                    "valid": valid,
                    "reason": reason,
                    "joints": joints,
                    # This is the latency of the shared batch, not a sum of
                    # two independent model calls.
                    "inference_ms": inference_ms,
                    "completed_at": completed_at,
                }

        return [results[track_id] for track_id in track_ids]

    def process(self, frame_num, point_cloud, track_indexes, track_id=0):
        return self.process_many(
            frame_num, point_cloud, track_indexes, [track_id])[0]


class MarsPoseWorker:
    """Background latest-frame worker; old queued frames are dropped."""

    def __init__(self, model_path, smooth_window=5):
        from tensorflow.keras.models import load_model

        model = load_model(str(Path(model_path)), compile=False)
        self.processor = MarsPoseProcessor(model, smooth_window=smooth_window)
        self.queue = Queue(maxsize=1)
        self.lock = threading.Lock()
        self.results = []
        self.active_ids = ()
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="mars-pose", daemon=True)
        self.thread.start()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def submit(self, frame_num, point_cloud, track_indexes, track_ids=(0,)):
        if isinstance(track_ids, (int, np.integer)):
            track_ids = (int(track_ids),)
        track_ids = tuple(dict.fromkeys(int(track_id) for track_id in track_ids))
        with self.lock:
            self.active_ids = track_ids
            if not track_ids:
                self.results = []
        item = (frame_num, point_cloud, track_indexes, track_ids)
        try:
            self.queue.put_nowait(item)
        except Full:
            try:
                self.queue.get_nowait()
            except Empty:
                pass
            self.queue.put_nowait(item)

    def latest(self):
        with self.lock:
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
        while not self.stop.is_set():
            try:
                item = self.queue.get(timeout=0.1)
            except Empty:
                continue
            try:
                frame_num, cloud, indexes, track_ids = item
                results = self.processor.process_many(
                    frame_num, cloud, indexes, track_ids)
            except Exception as exc:  # Visualization failure cannot stop radar.
                frame_num, _, _, track_ids = item
                results = [self.processor._invalid(
                    frame_num, track_id, f"inference error: {exc}")
                    for track_id in track_ids]
            with self.lock:
                # An in-flight batch may complete after a person disappeared.
                # Keep useful one-frame-old results for still-active IDs, but
                # never resurrect a track absent from the newest radar frame.
                active = set(self.active_ids)
                self.results = [result for result in results
                                if result["track_id"] in active]
