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
        self.assertEqual(result["joints"].shape, (19, 3))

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
