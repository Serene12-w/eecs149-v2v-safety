import importlib.util
import subprocess
import sys
import unittest
from pathlib import Path


class ScriptTests(unittest.TestCase):
    def test_direct_script_entry_from_outside_project(self):
        script = Path(__file__).resolve().parents[1] / "ti_radar_sender.py"
        result = subprocess.run([sys.executable, str(script), "--help"], cwd=script.parent,
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("--no-gui", result.stdout)


@unittest.skipUnless(importlib.util.find_spec("PySide6"), "GUI dependency not installed")
class DashboardTests(unittest.TestCase):
    def test_blank_fields_and_zero_heading(self):
        from vehicle_a.dashboard import connection
        self.assertEqual(connection({"cli_port": "  ", "heading_deg": ""}),
                         dict(cli_port="COM3", data_port="COM4", pi_ip="172.20.10.2",
                              local_ip="0.0.0.0", heading_deg=122.))
        self.assertEqual(connection({"heading_deg": 0})["heading_deg"], 0.)
        for values in ({"data_port": "com3"}, {"pi_ip": "bad"}, {"heading_deg": "nan"}):
            with self.assertRaises(ValueError):
                connection(values)

    def test_forward_is_up_and_left_is_left(self):
        from vehicle_a.dashboard import world_xy
        self.assertEqual(world_xy(0, 0, 100, 200, 50), (100, 200))
        self.assertEqual(world_xy(1, .5, 100, 200, 50), (75, 150))

    def test_projection_uses_command_heading_and_only_live_moving_poses(self):
        from vehicle_a.dashboard import projected_endpoint
        pose = {"x": .5, "y": -.1, "yaw_deg": 0}
        msg = {"state": "NORMAL", "velocity": {"cmd_vx": .3, "actual_vx": .2}}
        self.assertEqual(projected_endpoint(msg, pose), (2., -.1))
        pose["yaw_deg"] = 90
        x, y = projected_endpoint(msg, pose)
        self.assertAlmostEqual(x, .5)
        self.assertAlmostEqual(y, 1.4)
        self.assertIsNone(projected_endpoint(msg, None))
        self.assertIsNone(projected_endpoint(msg, {**pose, "yaw_deg": None}))
        self.assertIsNone(projected_endpoint({**msg, "state": "STOP"}, pose))
        for v in ({"actual_vx": 0, "cmd_vx": .3}, {"actual_vx": .2, "cmd_vx": 0},
                  {"actual_vx": .2}):
            self.assertIsNone(projected_endpoint({**msg, "velocity": v}, pose))

    def test_hide_stale_or_invalid_pose_without_suppressing_live_fsm(self):
        from vehicle_a.dashboard import pose_for_map
        msg = {"pose": {"x": 0., "y": 0., "yaw_deg": 20.}, "data_valid": False}
        self.assertEqual(pose_for_map(msg, "LIVE", 1), msg["pose"])
        self.assertIsNone(pose_for_map(msg, "STALE", 1))
        self.assertIsNone(pose_for_map({**msg, "pose_valid": False}, "LIVE", 1))
        self.assertIsNone(pose_for_map({**msg, "odom_age_ms": 1200}, "LIVE", 1))
        self.assertIsNone(pose_for_map({**msg, "odom_age_ms": 800,
                                        "controller_age_ms": 400}, "LIVE", 1))
        self.assertIsNone(pose_for_map({**msg, "odom_age_ms": 950}, "LIVE", 1, .1))
