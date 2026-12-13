"""Offline numeric comparison for the four xWR6843 TI Visualizer recording sets.

Run with TI's bundled Python from the repo root. JSON lacks UART bytes. Rebuild
the relevant TLVs from the quantized values, never transmit them to a device.
"""

from collections import Counter
import json
import math
from pathlib import Path
import struct
import sys

import numpy as np

from vehicle_a.radar_pipeline import RadarProcessor
from vehicle_a.ti_radar_sender import make_message, parse_frame
from vehicle_b.pi_ros_bridge import accept_packet


# Quantization verified against these recordings, NOT hardcoded in the live decoder.
UNITS = np.array([.01, .01, .00028, .00025, .04], dtype="f").astype(float)


def rebuild(frame, rotation, height):
    tlvs = []
    pts = np.asarray(frame["pointCloud"])
    raw = False
    if len(pts):
        # Some snapshots are saved before the Visualizer applies sensorPosition.
        for raw in (False, True):
            xyz = pts[:, :3] if raw else (pts[:, :3] - [0, 0, height]) @ rotation
            x, y, z = xyz.T
            polar = np.stack([np.arctan2(z, np.hypot(x, y)), np.arctan2(x, y), pts[:, 3],
                              np.linalg.norm(xyz, axis=1), pts[:, 4]], axis=1) / UNITS
            codes = np.rint(polar)
            if np.max(np.abs(polar-codes)) < 1e-6:
                break
        else:
            raise ValueError("Points do not match recording units")
        payload = struct.pack("<5f", *UNITS) + b"".join(
            struct.pack("<bbhHH", *row) for row in codes.astype(int))
        tlvs.append((1020, payload))
    targets = []
    for t in frame.get("trackData", []):
        pos = np.asarray(t[1:4])
        if not np.array_equal(pos, pos.astype("f")):
            pos = (pos-[0, 0, height]) @ rotation
            assert np.max(np.abs(pos-pos.astype("f"))) < 1e-10
        targets.append(struct.pack("<I27f", int(t[0]), *pos, *t[4:10], *([0]*16), *t[10:12]))
    if targets:
        tlvs.append((1010, b"".join(targets)))
    if "trackIndexes" in frame:
        tlvs.append((1011, bytes(map(int, frame["trackIndexes"]))))
    body = b"".join(struct.pack("<II", tag, len(b)) + b for tag, b in tlvs)
    size = (40+len(body)+31)//32*32
    header = struct.pack("<Q8I", 0x0708050603040102, 1, size, 0, frame["frameNum"],
                         0, len(pts), len(tlvs), 0)
    return (header+body).ljust(size, b"\0"), raw


def compare(root):
    sys.path.insert(0, str(root / "common"))
    from parseFrame import parseStandardFrame
    from graph_utilities import eulerRot

    totals, worst = Counter(), Counter()
    for group in sorted((root / "visualizer" / "binData").glob("*/")):
        previous = None
        files = sorted(group.glob("replay_*.json"), key=lambda f: int(f.stem.split("_")[-1]))
        if not files:
            continue
        seq = 0
        for path in files:
            data = json.loads(path.read_text(encoding="utf-8"))
            cfg = {s.split()[0]: s.split()[1:] for s in data["cfg"] if s.strip()}
            height, az, el = map(float, cfg["sensorPosition"])
            assert (height, az, el) == (1.5, 0, 15)
            rotation = np.array([eulerRot(*v, el, az) for v in np.eye(3)]).T
            if seq == 0:
                processor = RadarProcessor(2.5, -.8, 122, (-.3, 2.8, -1.2, 1.2), height, az, el)
            totals["files"] += 1
            for row in data["data"]:
                frame = row["frameData"]
                packet, raw = rebuild(frame, rotation, height)
                ref = parseStandardFrame(packet, data["demo"])
                fn, tracks, points, indexes = parse_frame(packet)
                assert ref["error"] == 0 and ref["frameNum"] == fn
                assert len(tracks) == ref.get("numDetectedTracks", 0) == frame.get("numDetectedTracks", 0)
                assert len(points or []) == ref.get("numDetectedPoints", 0) == frame.get("numDetectedPoints", 0)
                assert list(ref.get("trackIndexes", [])) == (indexes or [])
                for t, target in zip(tracks, ref.get("trackData", [])):
                    assert list(t.values()) == list(target[:7])
                    pos = processor.mounted_xyz(*target[1:4])
                    oracle = np.asarray(eulerRot(*target[1:4], el, az)) + [0, 0, height]
                    worst["target_m"] = max(worst["target_m"], math.dist(pos, oracle))
                if points:
                    cloud = ref["pointCloud"]
                    xyz = np.asarray(points)[:, :3]
                    assert np.array_equal(np.asarray(points)[:, 3], cloud[:, 3])
                    assert np.array_equal(np.asarray(points)[:, 4], cloud[:, 4])
                    mounted = np.array([processor.mounted_xyz(*q) for q in xyz])
                    oracle = cloud[:, :3] @ rotation.T + [0, 0, height]
                    recorded = np.asarray(frame["pointCloud"])[:, :3]
                    for name, delta in (("raw_m", xyz-cloud[:, :3]), ("mounted_m", mounted-oracle),
                                        ("recording_m", (xyz if raw else mounted)-recorded)):
                        worst[name] = max(worst[name], float(np.linalg.norm(delta, axis=1).max()))
                totals.update(frames=1, points=len(points or []), targets=len(tracks),
                              raw_frames=int(raw), empty_cloud=int(not points))
                now = seq*float(cfg["frameCfg"][4])/1000
                result = processor.process(fn, tracks, points, indexes, now)
                message = make_message("replay", seq, fn, now, result)
                _, previous = accept_packet(json.dumps(message, allow_nan=False).encode(), previous)
                totals["associated"] += int(result["association_valid"])
                seq += 1
        print(group.name, seq, "frames", flush=True)
    print(dict(totals), dict(worst))
    assert totals["points"] and max(worst.values()) < 1e-9


if __name__ == "__main__":
    compare(Path(sys.argv[1]).resolve())
