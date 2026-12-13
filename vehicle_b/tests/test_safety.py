import math
import unittest

from vehicle_b.safety import OdometryFrame, SafetyConfig, VehicleSafetyController


def person(tid=1, x=2, y=0, vx=0, vy=0, tracking="OBSERVED", **extra):
    return {"id": tid, "pos": [x, y], "vel": [vx, vy], "tracking": tracking,
            "activity": "STATIONARY", "speed_change": "STEADY", "age_ms": 0,
            "uncertainty_m": 0, "confidence": {"presence": "confirmed"}, **extra}


def snapshot(tracks=(), seq=0, **extra):
    return {"version": 2, "session_id": "a", "seq": seq, "fn": seq,
            "ts": 100, "frame_id": "world_b_start", "sensor_epoch": 0,
            "association_valid": True, "tracks": list(tracks), **extra}


class OdometryTests(unittest.TestCase):
    def test_initial_position_and_heading_define_world_frame(self):
        frame = OdometryFrame()
        frame.update(10, 20, math.pi/2, .2, 0, .1)
        pose = frame.update(10, 21, math.pi/2+.1, .2, 0, .1)
        self.assertAlmostEqual(pose["x"], 1)
        self.assertAlmostEqual(pose["y"], 0)
        self.assertAlmostEqual(pose["yaw_deg"], math.degrees(.1))
        self.assertAlmostEqual(frame.world_velocity[0], .2*math.cos(.1))
        self.assertAlmostEqual(frame.world_velocity[1], .2*math.sin(.1))

    def test_lateral_drift_is_reported(self):
        frame = OdometryFrame()
        frame.update(0, 0, 0, 0, 0, 0)
        self.assertAlmostEqual(frame.update(1, .3, .2, .1, 0, 0)["y"], .3)


class OriginalStopPolicyTests(unittest.TestCase):
    def setUp(self):
        self.core = VehicleSafetyController(SafetyConfig())

    def feed(self, now, tracks=(), x=0, y=0, yaw=0, **extra):
        if self.core.pose is None:
            self.core.update_odometry(0, 0, 0, 0, 0, 0, now)
        self.core.update_odometry(x, y, yaw, .1, 0, 0, now)
        self.core.update_tracks(snapshot(tracks, seq=round(now*100)+1, **extra), now)
        return self.core.step(now)

    def test_clear_scene_cruises_immediately_without_recovery_hold(self):
        result = self.feed(0)
        self.assertEqual((result["state"], result["velocity"]["cmd_vx"]), ("NORMAL", .3))

    def test_urgent_stop_and_immediate_release_match_original(self):
        result = self.feed(0, [person(activity="STARTING")])
        self.assertEqual((result["state"], result["velocity"]["cmd_vx"]), ("STOP", 0))
        self.assertEqual(self.feed(.05)["velocity"]["cmd_vx"], .3)
        self.assertEqual(self.feed(.1, [person(speed_change="ACCELERATING")])["state"], "STOP")

    def test_original_yield_speeds_and_stop_tolerance(self):
        for index, (x, expected) in enumerate(((0, .15), (1.2, .12), (1.46, 0))):
            result = self.feed(index*.1, [person(x=2, y=.6)], x=x)
            self.assertAlmostEqual(result["velocity"]["cmd_vx"], expected)
            self.assertEqual(result["state"], "STOP" if expected == 0 else "SLOW")

    def test_original_open_conflict_boundaries(self):
        for index, target in enumerate((person(x=1.5), person(x=2.4), person(y=.75), person(y=-.75))):
            self.assertEqual(self.feed(index*.1, [target])["velocity"]["cmd_vx"], .3)

    def test_lost_exited_and_missing_targets_follow_original_filter(self):
        self.feed(0, [person(activity="STARTING")])
        self.assertEqual(self.feed(.1, [person(tracking="LOST")])["velocity"]["cmd_vx"], .3)
        self.assertEqual(self.feed(.2, [person(tracking="EXITED")])["velocity"]["cmd_vx"], .3)
        self.assertEqual(self.feed(.3)["velocity"]["cmd_vx"], .3)

    def test_original_near_robot_filter_is_preserved(self):
        result = self.feed(0, [person(x=1.6, activity="STARTING")], x=1.5)
        self.assertEqual(result["velocity"]["cmd_vx"], .3)

    def test_original_tentative_and_weak_track_rules(self):
        result = self.feed(0, [person(tracking="TENTATIVE", confidence={"presence": "tentative"})])
        self.assertEqual(result["velocity"]["cmd_vx"], .3)
        self.assertEqual(self.feed(.1, [person(tracking="WEAK")])["state"], "SLOW")

    def test_radar_watchdog_is_preserved(self):
        self.assertEqual(self.core.step(0)["reason"], "RADAR_STALE")
        self.feed(0)
        self.assertEqual(self.core.step(.51)["velocity"]["cmd_vx"], 0)

    def test_no_new_odom_watchdog_is_added(self):
        self.feed(0)
        self.core.update_tracks(snapshot(seq=2), 1)
        result = self.core.step(1)
        self.assertEqual(result["velocity"]["cmd_vx"], .3)
        self.assertFalse(result["data_valid"])

    def test_no_new_association_epoch_or_prediction_stop(self):
        self.feed(0)
        result = self.feed(.1, [person(x=1, y=.2, vx=-2)], sensor_epoch=1, association_valid=False)
        self.assertEqual(result["velocity"]["cmd_vx"], .3)

    def test_goal_has_original_unlatched_threshold(self):
        self.assertEqual(self.feed(0, x=2.5)["reason"], "GOAL_REACHED")
        self.assertEqual(self.feed(.1, x=2.49)["velocity"]["cmd_vx"], .3)

    def test_original_raw_odom_x_remains_the_control_coordinate(self):
        self.core.update_odometry(10, 20, math.pi/2, 0, 0, 0, 0)
        self.core.update_tracks(snapshot(), 0)
        result = self.core.step(0)
        self.assertEqual(result["pose"]["x"], 0)
        self.assertEqual(result["control_x_m"], 10)
        self.assertEqual(result["state"], "STOP")

    def test_world_y_yaw_and_measured_speed_remain_in_status(self):
        result = self.feed(0, x=.7, y=.15, yaw=.2)
        self.assertEqual(result["pose"]["y"], .15)
        self.assertAlmostEqual(result["pose"]["yaw_deg"], math.degrees(.2), places=1)
        self.assertEqual(result["velocity"]["actual_vx"], .1)
        self.assertAlmostEqual(result["velocity"]["world_vy"], .1*math.sin(.2))
        self.assertIsNone(result["conflict"]["closest_time_s"])


if __name__ == "__main__":
    unittest.main()
