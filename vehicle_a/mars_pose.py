"""Optional experimental MARS pose inference for Vehicle A visualization.

The worker keeps only the newest associated point cloud.  Pose inference must
never delay the radar/UDP safety path, and its output is not sent to Vehicle B.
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

    def __init__(self, model, smooth_window=5, adapter=None):
        if smooth_window < 1:
            raise ValueError("smooth_window must be positive")
        self.model = model
        self.adapter = adapter or MarsFeatureAdapter()
        self.history = deque(maxlen=int(smooth_window))

    def process(self, frame_num, point_cloud, track_indexes, track_id=0):
        feature = self.adapter.convert(point_cloud, track_indexes, track_id)
        if feature is None:
            self.history.clear()
            return {"frame_num": frame_num, "valid": False,
                    "reason": "insufficient associated points", "joints": None,
                    "inference_ms": None, "completed_at": time.monotonic()}
        started = time.perf_counter()
        prediction = self.model.predict(feature[None, ...], verbose=0)[0]
        inference_ms = (time.perf_counter() - started) * 1000.0
        self.history.append(np.asarray(prediction, dtype=np.float32))
        joints = prediction_to_joints(np.median(np.stack(self.history), axis=0))
        valid, reason = validate_pose(joints)
        return {"frame_num": frame_num, "valid": valid, "reason": reason,
                "joints": joints, "inference_ms": inference_ms,
                "completed_at": time.monotonic()}


class MarsPoseWorker:
    """Background latest-frame worker; old queued frames are dropped."""

    def __init__(self, model_path, smooth_window=5, session=lambda: True):
        self.model_path = model_path
        self.smooth_window = smooth_window
        self.session = session
        self.status = "Waiting for points"
        self.queue = Queue(maxsize=1)
        self.lock = threading.Lock()
        self.result = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name="mars-pose", daemon=True)
        self.thread.start()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def submit(self, frame_num, point_cloud, track_indexes, track_id=0, token=True):
        item = (frame_num, point_cloud, track_indexes, track_id)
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
            if self.result is None or self.result["session"] is not token:
                return None
            result = dict(self.result)
            if result.get("joints") is not None:
                result["joints"] = self.result["joints"].copy()
            return result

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
                    processor = MarsPoseProcessor(model, smooth_window=self.smooth_window)
                    self.status = None
                except Exception as exc:
                    previous = token
                    self.status = "MARS unavailable"
                    print(f"MARS overlay disabled: {exc}", flush=True)
                continue  # The input queued before model loading is stale.
            if token is not previous:
                processor.history.clear()
                previous = token
            try:
                result = processor.process(*item)
            except Exception as exc:  # Visualization failure cannot stop radar.
                result = {"frame_num": item[0], "valid": False,
                          "reason": f"inference error: {exc}", "joints": None,
                          "inference_ms": None, "completed_at": time.monotonic()}
            with self.lock:
                result["session"] = token
                self.result = result
