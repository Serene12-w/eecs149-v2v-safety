import unittest

import numpy as np

from vehicle_a.mars_pose import (
    MarsFeatureAdapter, MarsPoseProcessor, pose_matches_association,
    prediction_to_joints, validate_pose
)


class FakeModel:
    def __init__(self, output):
        self.output = np.asarray(output, dtype=np.float32)

    def predict(self, feature, verbose=0):
        self.last_shape = feature.shape
        return self.output[None, :]


class TrackAwareFakeModel:
    def predict(self, features, verbose=0):
        self.last_shape = features.shape
        outputs = np.zeros((len(features), 57), dtype=np.float32)
        # Every joint gets the first associated point's X coordinate.  This
        # makes it easy to detect accidental smoothing across two track IDs.
        outputs[:, :19] = features[:, 0, 0, 0, None]
        return outputs


class SequenceFakeModel:
    def __init__(self, outputs):
        self.outputs = [np.asarray(output, dtype=np.float32) for output in outputs]

    def predict(self, features, verbose=0):
        return self.outputs.pop(0)[None, :]


class MarsPoseTests(unittest.TestCase):
    def test_adapter_keeps_xyz_doppler_and_normalizes_snr(self):
        points = [(i/100, 1.0, 0.0, 0.25, 40.0) for i in range(12)]
        feature = MarsFeatureAdapter().convert(points, [0]*12, 0)
        self.assertEqual(feature.shape, (8, 8, 5))
        rows = feature.reshape(64, 5)[:12]
        self.assertTrue(np.allclose(rows[:, 3], 0.25))
        expected = (np.log1p(40.0)-3.7266614437)/1.1308714151
        self.assertTrue(np.allclose(rows[:, 4], expected))

    def test_four_value_points_remain_supported_with_zero_doppler(self):
        points = [(0.0, 1.0, 0.0, 20.0)]*10
        rows = MarsFeatureAdapter().convert(points, [0]*10).reshape(64, 5)
        self.assertTrue(np.all(rows[:10, 3] == 0))

    def test_prediction_axis_blocks_decode_to_nineteen_joints(self):
        prediction = np.arange(57, dtype=np.float32)
        joints = prediction_to_joints(prediction)
        self.assertEqual(joints.shape, (19, 3))
        self.assertEqual(tuple(joints[0]), (0, 19, 38))

    def test_obvious_long_bone_is_invalid(self):
        joints = np.zeros((19, 3), dtype=np.float32)
        joints[1, 0] = 2.0
        self.assertFalse(validate_pose(joints)[0])

    def test_processor_runs_model_on_single_feature(self):
        prediction = np.zeros(57, dtype=np.float32)
        model = FakeModel(prediction)
        processor = MarsPoseProcessor(model)
        result = processor.process(7, [(0, 1, 0, 0, 20)]*10, [0]*10)
        self.assertEqual(model.last_shape, (1, 8, 8, 5))
        self.assertEqual(result["frame_num"], 7)
        self.assertEqual(result["track_id"], 0)
        self.assertEqual(result["joints"].shape, (19, 3))

    def test_two_tracks_use_one_batch_and_independent_smoothing(self):
        model = TrackAwareFakeModel()
        processor = MarsPoseProcessor(model, smooth_window=5)
        points = ([(0.1, 1, 0, 0, 20)]*10 +
                  [(0.8, 1, 0, 0, 20)]*10)
        results = processor.process_many(8, points, [0]*10+[2]*10, [0, 2])
        self.assertEqual(model.last_shape, (2, 8, 8, 5))
        self.assertEqual([result["track_id"] for result in results], [0, 2])
        self.assertAlmostEqual(float(results[0]["joints"][0, 0]), 0.1)
        self.assertAlmostEqual(float(results[1]["joints"][0, 0]), 0.8)

    def test_sparse_consecutive_clouds_are_accumulated(self):
        model = FakeModel(np.zeros(57, dtype=np.float32))
        processor = MarsPoseProcessor(model, accumulation_frames=3)
        first = processor.process(10, [(0, 1, 0, 0, 20)]*6, [0]*6)
        second = processor.process(11, [(0.1, 1, 0, 0, 20)]*6, [0]*6)
        self.assertFalse(first["valid"])
        self.assertTrue(second["valid"])
        self.assertEqual(model.last_shape, (1, 8, 8, 5))

    def test_pose_is_anchored_to_ti_horizontal_track_center(self):
        model = FakeModel(np.zeros(57, dtype=np.float32))
        processor = MarsPoseProcessor(model)
        result = processor.process(
            12, [(0, 1, 0, 0, 20)]*10, [0]*10,
            track_center=(0.8, 2.0, 1.0))
        self.assertAlmostEqual(float(result["joints"][0, 0]), 0.8)
        self.assertAlmostEqual(float(result["joints"][0, 1]), 2.0)

    def test_short_point_gap_holds_last_valid_pose(self):
        model = FakeModel(np.zeros(57, dtype=np.float32))
        processor = MarsPoseProcessor(model, hold_seconds=0.30)
        accepted = processor.process(
            13, [(0, 1, 0, 0, 20)]*10, [0]*10,
            track_center=(0.5, 1.0, 1.0))
        held = processor.process(
            14, [], [], track_center=(0.6, 1.0, 1.0))
        self.assertTrue(accepted["valid"])
        self.assertTrue(held["valid"])
        self.assertTrue(held["held"])
        self.assertAlmostEqual(float(held["joints"][0, 0]), 0.6)

    def test_single_large_relative_joint_jump_is_held(self):
        normal = np.zeros(57, dtype=np.float32)
        jumped = normal.copy()
        jumped[3] = 0.8
        model = SequenceFakeModel([normal, jumped])
        processor = MarsPoseProcessor(
            model, smooth_window=1, jump_threshold_m=0.60,
            hold_seconds=0.30)
        first = processor.process(15, [(0, 1, 0, 0, 20)]*10, [0]*10)
        second = processor.process(16, [(0, 1, 0, 0, 20)]*10, [0]*10)
        self.assertFalse(first["held"])
        self.assertTrue(second["valid"])
        self.assertTrue(second["held"])
        self.assertTrue(np.allclose(second["joints"], first["joints"]))

    def test_missing_support_clears_old_pose_smoothing_history(self):
        model = FakeModel(np.ones(57, dtype=np.float32))
        processor = MarsPoseProcessor(model, smooth_window=5)
        points = [(0, 1, 0, 0, 20)]*10
        processor.process(7, points, [0]*10)
        processor.process(8, points[:3], [0]*3)
        result = processor.process(9, points, [0]*10)
        self.assertTrue(np.allclose(result["joints"], 1.0))

    def test_pose_requires_recent_frame_and_minimum_track_support(self):
        pose = {"frame_num": 0xFFFFFFFF}
        self.assertTrue(pose_matches_association(pose, 1, [0]*10, 0))
        self.assertFalse(pose_matches_association(pose, 3, [0]*10, 0))
        self.assertFalse(pose_matches_association(pose, 1, [0]*3, 0))


if __name__ == "__main__":
    unittest.main()
