import math
import unittest

from vehicle_a.radar_pipeline import RadarProcessor


def track(tid=1, x=0.0, y=1.0, vx=0.0, vy=0.0):
    return {"id": tid, "x_m": x, "y_m": y, "z_m": 0.0,
            "vx_mps": vx, "vy_mps": vy, "vz_mps": 0.0}


class RadarPipelineTests(unittest.TestCase):
    def test_ti_display_uses_mount_once_and_excludes_world_yaw(self):
        for yaw in (0, 122, 180):
            processor = RadarProcessor(2.5, -.8, yaw, (-.3, 2.8, -1.2, 1.2), 1.5, 0, 15)
            x, y, z = processor.mounted_xyz(.5, 2., 0.)
            self.assertAlmostEqual(x, .5)
            self.assertAlmostEqual(y, 1.93185165)
            self.assertAlmostEqual(z, .98236191)

    def processor(self, **kwargs):
        return RadarProcessor(radar_x=2.5, radar_y=-0.8, heading_deg=122,
                              roi=(0.0, 4.0, -2.0, 2.0),
                              sensor_height=0.0, azimuth_tilt_deg=0.0,
                              elevation_tilt_deg=0.0, **kwargs)

    def test_nonfinite_calibration_is_rejected_before_sending(self):
        for heading, roi in ((float("nan"), (0, 4, -2, 2)),
                             (122, (0, float("inf"), -2, 2))):
            with self.subTest(heading=heading, roi=roi), self.assertRaises(ValueError):
                RadarProcessor(2.5, -0.8, heading, roi)

    def test_world_position_and_velocity_use_radar_heading(self):
        p = self.processor()
        t = p.to_world(track(x=0, y=math.sqrt(0.89), vx=1, vy=0))
        self.assertAlmostEqual(t["x_m"], 2.0, places=2)
        self.assertAlmostEqual(t["y_m"], 0.0, places=2)
        self.assertAlmostEqual(t["vx_mps"], math.sin(math.radians(122)))
        self.assertAlmostEqual(t["vy_mps"], -math.cos(math.radians(122)))

    def test_indexes_use_previous_frame_cloud_and_confirm_after_five_supported_frames(self):
        p = self.processor()
        cloud = [(0.0, 1.0, 0.0, 10.0)] * 15
        p.process(1, [track()], cloud, None, 0.0)
        for frame in range(2, 6):
            out = p.process(frame, [track()], cloud, [1] * 15, frame * 0.055)
            self.assertEqual(out["tracks"][0]["tracking_state"], "TENTATIVE")
        out = p.process(6, [track()], cloud, [1] * 15, 6 * 0.055)
        self.assertEqual(out["association_frame_num"], 5)
        self.assertEqual(out["tracks"][0]["support_points"], 15)
        self.assertEqual(out["tracks"][0]["tracking_state"], "OBSERVED")

    def test_weak_support_survives_stationary_period_then_coasts_and_is_lost(self):
        p = self.processor()
        strong = [(0.0, 1.0, 0.0, 10.0)] * 15
        weak = strong[:3]
        p.process(1, [track()], strong, None, 0.0)
        for frame in range(2, 16):
            p.process(frame, [track()], strong, [1] * 15, frame * 0.055)
        p.process(16, [track()], weak, [1] * 15, 0.88)
        out = p.process(17, [track()], weak, [1] * 3, 0.935)
        self.assertEqual(out["tracks"][0]["tracking_state"], "WEAK")
        self.assertEqual(out["tracks"][0]["activity_state"], "STATIONARY")
        out = p.process(18, [], [], [1] * 3, 0.99)
        self.assertEqual(out["tracks"][0]["tracking_state"], "COASTING")
        out = p.process(19, [], [], [], 2.0)
        self.assertEqual(out["tracks"][0]["tracking_state"], "LOST")
        self.assertEqual(out["tracks"][0]["activity_state"], "UNKNOWN")
        self.assertEqual(out["tracks"][0]["last_activity"], "STATIONARY")

    def test_missing_or_mismatched_indexes_never_create_point_support(self):
        p = self.processor()
        cloud = [(0.0, 1.0, 0.0, 10.0)] * 15
        p.process(1, [track()], cloud, None, 0.0)
        out = p.process(2, [track()], cloud, [1] * 14, 0.055)
        self.assertFalse(out["association_valid"])
        self.assertIsNone(out["tracks"][0]["support_points"])
        self.assertEqual(out["tracks"][0]["tracking_state"], "TENTATIVE")

    def test_large_time_gap_cannot_pair_old_cloud_with_new_indexes(self):
        p = self.processor()
        cloud = [(0.0, 1.0, 0.0, 10.0)] * 15
        p.process(1, [track()], cloud, None, 0.0)
        out = p.process(2, [track()], cloud, [1] * 15, 1.0)
        self.assertFalse(out["association_valid"])
        self.assertIsNone(out["tracks"][0]["support_points"])

    def test_many_points_far_from_track_do_not_count_as_strong_support(self):
        p = self.processor()
        distant = [(2.0, 3.0, 0.0, 10.0)] * 20
        p.process(1, [track()], distant, None, 0.0)
        out = p.process(2, [track()], distant, [1] * 20, 0.055)
        self.assertEqual(out["tracks"][0]["tracking_state"], "TENTATIVE")
        self.assertEqual(out["tracks"][0]["confidence"]["support"], "inconsistent")

    def test_confirmed_track_exits_only_after_buffer_and_duration(self):
        p = RadarProcessor(0.0, 0.0, 90.0, (0.0, 2.0, -1.0, 1.0))
        cloud = [(1.9, 0.0, 0.0, 10.0)] * 15
        p.process(1, [track(x=1.9, y=0)], cloud, None, 0.0)
        for frame in range(2, 7):
            p.process(frame, [track(x=1.9, y=0)], cloud, [1] * 15, frame * 0.055)
        outside = [(2.2, 0.0, 0.0, 10.0)] * 15
        out = p.process(7, [track(x=2.2, y=0, vx=0.1)], outside, [1] * 15, 0.4)
        self.assertNotEqual(out["tracks"][0]["tracking_state"], "EXITED")
        for frame, now in [(8, 0.5), (9, 0.6)]:
            p.process(frame, [track(x=2.2, y=0, vx=0.1)], outside, [1] * 15, now)
        out = p.process(10, [track(x=2.2, y=0, vx=0.1)], outside, [1] * 15, 0.71)
        self.assertEqual(out["tracks"][0]["tracking_state"], "EXITED")

    def test_one_cloud_near_two_confirmed_tracks_marks_identity_ambiguous(self):
        p = RadarProcessor(0.0, 0.0, 90.0, (0.0, 2.0, -1.0, 1.0))
        cloud = [(1.0, 0.0, 0.0, 10.0)] * 15 + [(1.2, 0.0, 0.0, 10.0)] * 15
        tracks = [track(1, 1.0, 0), track(2, 1.2, 0)]
        p.process(1, tracks, cloud, None, 0.0)
        for frame in range(2, 7):
            p.process(frame, tracks, cloud, [1] * 15 + [2] * 15, frame * 0.055)
        out = p.process(7, tracks, cloud, [1] * 15 + [2] * 15, 0.385)
        self.assertEqual({t["tracking_state"] for t in out["tracks"]}, {"AMBIGUOUS"})

    def test_activity_uses_speed_window_and_starting_duration(self):
        p = RadarProcessor(0.0, 0.0, 90.0, (0.0, 3.0, -1.0, 1.0))
        previous_count = None
        seen = []
        for frame in range(1, 40):
            now = frame * 0.055
            speed = 0.0 if frame <= 17 else 0.2
            x = 1.0 if frame <= 17 else 1.0 + 0.2 * (frame-17) * 0.055
            cloud = [(x, 0.0, 0.0, 10.0)] * 15
            out = p.process(frame, [track(x=x, y=0, vx=speed)], cloud,
                            None if previous_count is None else [1] * previous_count, now)
            previous_count = len(cloud)
            if out["tracks"]:
                seen.append(out["tracks"][0]["activity_state"])
        self.assertIn("STATIONARY", seen)
        self.assertIn("STARTING", seen)
        self.assertEqual(seen[-1], "SLOW_MOVING")

    def test_tentative_confirmation_history_survives_one_missing_frame(self):
        p = self.processor()
        cloud = [(0.0, 1.0, 0.0, 10.0)] * 15
        p.process(1, [track()], cloud, None, 0.0)
        for frame in (2, 3, 4):
            p.process(frame, [track()], cloud, [1] * 15, frame * 0.055)
        p.process(5, [], [], [1] * 15, 0.275)
        p.process(6, [track()], cloud, [], 0.330)
        p.process(7, [track()], cloud, [1] * 15, 0.385)
        out = p.process(8, [track()], cloud, [1] * 15, 0.440)
        self.assertEqual(out["tracks"][0]["tracking_state"], "OBSERVED")

    def test_confirmation_point_threshold_is_adjustable(self):
        p = self.processor(confirm_points=20)
        fifteen = [(0.0, 1.0, 0.0, 10.0)] * 15
        p.process(1, [track()], fifteen, None, 0.0)
        for frame in range(2, 7):
            out = p.process(frame, [track()], fifteen, [1] * 15, frame * 0.055)
        self.assertEqual(out["tracks"][0]["tracking_state"], "TENTATIVE")
        twenty = fifteen + fifteen[:5]
        p.process(7, [track()], twenty, [1] * 15, 0.385)
        for frame in range(8, 13):
            out = p.process(frame, [track()], twenty, [1] * 20, frame * 0.055)
        self.assertEqual(out["tracks"][0]["tracking_state"], "OBSERVED")

    def test_radar_frame_counter_restart_clears_old_tracks(self):
        p = self.processor()
        cloud = [(0.0, 1.0, 0.0, 10.0)] * 15
        p.process(100, [track()], cloud, None, 0.0)
        for frame in range(101, 106):
            p.process(frame, [track()], cloud, [1] * 15, (frame-100) * 0.055)
        out = p.process(1, [], [], None, 0.4)
        self.assertEqual(out["tracks"], [])
        self.assertFalse(out["association_valid"])
        self.assertEqual(out["sensor_epoch"], 1)


if __name__ == "__main__":
    unittest.main()
