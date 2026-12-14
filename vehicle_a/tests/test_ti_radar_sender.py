import io
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch

from vehicle_a.ti_radar_sender import (
    MAGIC, format_status, make_message, parse_frame, read_frame, read_mount,
    select_mars_track_ids, send_cfg
)


def frame(frame_num, target=None):
    payload = b"" if target is None else struct.pack("<I27f", target[0], *target[1:], *([0.0] * 21))
    tlv = b"" if target is None else struct.pack("<II", 1010, len(payload)) + payload
    total = ((40 + len(tlv) + 31) // 32) * 32
    header = struct.pack("<8s8I", MAGIC, 1, total, 0, frame_num, 0, 0, int(target is not None), 0)
    return header + tlv + bytes(total - 40 - len(tlv))


class TiRadarSenderTests(unittest.TestCase):
    def test_invalid_padding_and_missing_cloud_are_not_clear_scenes(self):
        for packet, offset, value in [(frame(9)+bytes(32), 12, 96), (frame(1), 28, 31)]:
            corrupt = bytearray(packet)
            struct.pack_into("<I", corrupt, offset, value)
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                parse_frame(corrupt)

    @patch("vehicle_a.ti_radar_sender.time.sleep")
    def test_cli_requires_confirmation_for_this_command(self, sleep):
        cfg = Mock()
        cfg.read_text.return_value = "sensorStart"
        echo = b"mmwDemo:/>sensorStart\n"
        for replies in [[echo, b""], [b"Done\n", echo, b"ERROR\n"], [b"Done\n", b""]]:
            cli = Mock()
            cli.readline.side_effect = replies
            with self.assertRaises(RuntimeError):
                send_cfg(cli, cfg)
        cli = Mock()
        cli.readline.side_effect = [b"Done\n", echo, b"\r\n", b"Starting...\n", b"Done\r\n"]
        send_cfg(cli, cfg)
        self.assertEqual(cli.readline.call_count, 5)

    def test_reader_finds_next_complete_frame(self):
        packet = frame(41)
        self.assertEqual(read_frame(io.BytesIO(b"junk" + packet)), packet)

    def test_target_frame_preserves_ti_sensor_coordinates(self):
        number, tracks, points, indexes = parse_frame(frame(42, (12, 0.5, 3.0, 1.2, -0.1, 0.2, 0.0)))
        self.assertEqual(number, 42)
        self.assertIsNone(points)
        self.assertIsNone(indexes)
        self.assertEqual(tracks[0]["id"], 12)
        for key, expected in {"x_m": 0.5, "y_m": 3.0, "z_m": 1.2,
                              "vx_mps": -0.1, "vy_mps": 0.2, "vz_mps": 0.0}.items():
            self.assertAlmostEqual(tracks[0][key], expected)

    def test_empty_valid_frame_is_an_empty_snapshot(self):
        number, tracks, points, indexes = parse_frame(frame(43))
        self.assertEqual(make_message("trial", 7, number, 1234.56,
                                      {"tracks": [], "association_valid": False,
                                       "sensor_epoch": 0}), {
            "version": 2, "session_id": "trial", "seq": 7,
            "fn": 43, "ts": 1234.56, "frame_id": "world_b_start",
            "association_valid": False, "sensor_epoch": 0, "tracks": [],
        })

    def test_experimental_pose_is_not_sent_to_vehicle_b(self):
        processed = {"tracks": [], "association_valid": True, "sensor_epoch": 0,
                     "mars_poses": [{"valid": True, "joints": [[0, 0, 0]]*19}]}
        message = make_message("trial", 8, 44, 1234.57, processed)
        self.assertNotIn("mars_poses", message)
        self.assertNotIn("joints", str(message))

    def test_mars_auto_selects_two_best_supported_live_tracks(self):
        tracks = [{"id": 0}, {"id": 2}, {"id": 4}]
        indexes = [0]*12 + [2]*20 + [4]*5 + [255]*30
        self.assertEqual(select_mars_track_ids(tracks, indexes), [2, 0])
        self.assertEqual(select_mars_track_ids(
            tracks, indexes, max_tracks=2, pinned_track_id=4), [4])
        self.assertEqual(select_mars_track_ids(
            tracks, indexes, max_tracks=2, pinned_track_id=9), [])

    def test_compressed_cloud_and_target_indexes_are_decoded(self):
        units = struct.pack("<5f", 0.01, 0.01, 0.1, 0.01, 0.1)
        points = units + struct.pack("<bbhHH", 0, 0, 0, 100, 50)
        points += struct.pack("<bbhHH", 0, 100, 0, 100, 20)
        tlvs = [(1020, points), (1011, bytes([7, 255]))]
        payload = b"".join(struct.pack("<II", kind, len(data)) + data for kind, data in tlvs)
        total = ((40 + len(payload) + 31) // 32) * 32
        header = struct.pack("<8s8I", MAGIC, 1, total, 0, 45, 0, 2, len(tlvs), 0)
        number, tracks, cloud, indexes = parse_frame(header + payload + bytes(total - 40 - len(payload)))
        self.assertEqual(number, 45)
        self.assertEqual(tracks, [])
        self.assertEqual(indexes, [7, 255])
        self.assertEqual(len(cloud), 2)
        self.assertAlmostEqual(cloud[0][0], 0.0)
        self.assertAlmostEqual(cloud[0][1], 1.0)
        self.assertAlmostEqual(cloud[0][3], 0.0, places=6)
        self.assertAlmostEqual(cloud[0][4], 5.0, places=6)

    def test_truncated_frame_is_rejected(self):
        with self.assertRaises(ValueError):
            parse_frame(frame(44)[:-1])

    def test_mount_is_read_from_the_same_cfg_sent_to_radar(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "radar.cfg"
            path.write_text("frameCfg 0 2 96 0 55 1 0\nsensorPosition 1.5 0 15\n")
            self.assertEqual(read_mount(path), (1.5, 0.0, 15.0))

    def test_terminal_line_shows_world_position_and_states(self):
        line = format_status(8, 42, {"association_valid": True, "cloud_points": 15,
                                     "tracks": [{"id": 1, "pos": [2.0, 0.1],
                                                 "vel": [-0.2, 0.0], "tracking_state": "WEAK",
                                                 "activity_state": "STATIONARY",
                                                 "confidence": {"presence": "confirmed",
                                                                "support": "weak", "identity": "stable"},
                                                 "support_points": 3, "observation_age_ms": 0}]},
                             650)
        self.assertIn("W=(2.00,+0.10)", line)
        self.assertIn("WEAK", line)
        self.assertIn("STATIONARY", line)
