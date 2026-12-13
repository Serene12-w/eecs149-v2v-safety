import json
import unittest

from vehicle_b.pi_ros_bridge import accept_packet
from test_safety import person, snapshot


class BridgeTests(unittest.TestCase):
    def test_nullable_position_is_not_a_silent_packet_loss(self):
        packet, _ = accept_packet(json.dumps(snapshot([person(pos=None)])).encode(), None)
        self.assertIsNone(packet["tracks"][0]["pos"])

    def test_bad_fields_and_repeated_sequence_are_rejected(self):
        packet, previous = accept_packet(json.dumps(snapshot()).encode(), None)
        for invalid in (packet, snapshot([person(), person()], seq=1),
                        snapshot([person(age_ms=-1)], seq=1), snapshot(seq=1, frame_id="odom")):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                accept_packet(json.dumps(invalid).encode(), previous)

    def test_missing_position_and_wrong_status_types_do_not_crash_callback(self):
        no_position = {k: v for k, v in person().items() if k != "pos"}
        for track in (no_position, person(tracking=[]), person(confidence={"presence": []})):
            with self.subTest(track=track), self.assertRaises(ValueError):
                accept_packet(json.dumps(snapshot([track])).encode(), None)
