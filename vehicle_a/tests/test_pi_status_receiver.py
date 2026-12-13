import json
import socket
import time
import unittest

from vehicle_a.pi_status_receiver import PiStatusReceiver, parse_status


STATUS = {"seq": 82, "state": "STOP", "distance_m": 0.85,
          "remaining_m": 1.15, "pose": {"x": 0.85, "y": 0.0},
          "velocity": {"actual_vx": 0.0}}


class PiStatusReceiverTests(unittest.TestCase):
    def test_reordered_udp_does_not_replace_newer_controller_state(self):
        newer = {**STATUS, "session_id": "relay", "seq": 82}
        older = {**newer, "seq": 81, "state": "NORMAL"}
        with PiStatusReceiver("127.0.0.1", 0) as receiver:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(json.dumps(newer).encode(), receiver.address)
                sender.sendto(json.dumps(older).encode(), receiver.address)
            deadline = time.monotonic()+1
            while "dropped=1" not in receiver.format_status() and time.monotonic() < deadline:
                time.sleep(.01)
            line = receiver.format_status()
            self.assertIn("seq=82", line)
            self.assertIn("state=STOP", line)
            self.assertIn("dropped=1", line)
    def test_controller_risk_yaw_and_staleness_are_visible(self):
        status = {**STATUS, "risk": "HIGH", "reason": "PREDICTED_CONFLICT",
                  "data_valid": True, "controller_stale": True, "controller_age_ms": 900,
                  "pose": {"x": .85, "y": .12, "yaw_deg": 8.5},
                  "velocity": {"actual_vx": .1, "cmd_vx": 0., "world_vy": .015}}
        with PiStatusReceiver("127.0.0.1", 0) as receiver:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(json.dumps(status).encode(), receiver.address)
            deadline = time.monotonic()+2
            while "seq=82" not in receiver.format_status() and time.monotonic() < deadline:
                time.sleep(.01)
            line = receiver.format_status()
            for value in ("STALE", "risk=HIGH", "reason=PREDICTED_CONFLICT", "yaw=8.5deg", "world_vy=+0.015"):
                self.assertIn(value, line)

    def test_valid_status_keeps_world_coordinates(self):
        self.assertEqual(parse_status(json.dumps(STATUS).encode()), STATUS)

    def test_invalid_json_missing_fields_and_nonfinite_values_are_rejected(self):
        for payload in (b"broken", b"[]", b"{}",
                        b"["*1100 + b"]"*1100,
                        json.dumps({**STATUS, "distance_m": 10**350}).encode(),
                        json.dumps({**STATUS, "state": "invalid"}).encode(),
                        json.dumps({**STATUS, "odom_age_ms": -4}).encode(),
                        json.dumps({**STATUS, "controller_age_ms": "old"}).encode(),
                        json.dumps({**STATUS, "distance_m": float("nan")}).encode(),
                        json.dumps({**STATUS, "pose": {"x": 0, "y": None}}).encode()):
            with self.subTest(payload=payload), self.assertRaises(ValueError):
                parse_status(payload)

    def test_waiting_does_not_block_and_context_releases_port(self):
        with PiStatusReceiver("127.0.0.1", 0) as receiver:
            address = receiver.address
            self.assertIn("WAITING", receiver.format_status())
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.bind(address)

    def test_udp_receiver_survives_bad_packet_and_marks_old_data_stale(self):
        with PiStatusReceiver("127.0.0.1", 0, stale_seconds=0.1) as receiver:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
                sender.sendto(b"broken", receiver.address)
                sender.sendto(json.dumps(STATUS).encode(), receiver.address)
            deadline = time.monotonic() + 2.0
            while "seq=82" not in receiver.format_status() and time.monotonic() < deadline:
                time.sleep(0.01)
            line = receiver.format_status()
            self.assertIn("state=STOP", line)
            self.assertIn("W=(0.85,+0.00)", line)
            self.assertIn("actual_vx=+0.00m/s", line)
            self.assertIn("dropped=1", line)
            line = receiver.format_status(now=time.monotonic() + 1.0)
            self.assertIn("STALE", line)
            self.assertIn("seq=82", line)


if __name__ == "__main__":
    unittest.main()
