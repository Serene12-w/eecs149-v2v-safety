import unittest

import numpy as np

from vehicle_a.mars_pose import (
    MarsFeatureAdapter, MarsPoseProcessor, prediction_to_joints, validate_pose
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


if __name__ == "__main__":
    unittest.main()
