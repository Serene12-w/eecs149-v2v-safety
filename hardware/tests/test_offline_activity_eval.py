import unittest

from hardware.offline_activity_eval import ActivityClassifier


def feed(classifier, speeds, start=0.0, step=0.1):
    outputs = []
    for index, speed in enumerate(speeds):
        outputs.append(classifier.update(0, start + index * step, speed))
    return outputs


class ActivityClassifierTest(unittest.TestCase):
    def test_sustained_motion_becomes_moving(self):
        outputs = feed(ActivityClassifier(), [0.60] * 12)
        self.assertEqual(outputs[0][0], "UNKNOWN")
        self.assertEqual(outputs[-1][0], "MOVING")

    def test_sustained_low_speed_becomes_stationary(self):
        outputs = feed(ActivityClassifier(), [0.0] * 15)
        self.assertEqual(outputs[0][0], "UNKNOWN")
        self.assertEqual(outputs[-1][0], "STATIONARY")

    def test_motion_after_stationary_enters_starting(self):
        classifier = ActivityClassifier()
        feed(classifier, [0.0] * 15)
        outputs = feed(classifier, [0.70] * 10, start=1.5)
        self.assertIn("STARTING", [activity for activity, _, _ in outputs])

    def test_brief_slowdown_does_not_immediately_leave_moving(self):
        classifier = ActivityClassifier()
        feed(classifier, [0.70] * 12)
        outputs = feed(classifier, [0.0] * 2, start=1.2)
        self.assertTrue(all(activity == "MOVING"
                            for activity, _, _ in outputs))

    def test_speed_trend_detects_acceleration_and_deceleration(self):
        accelerating = feed(ActivityClassifier(),
                            [0.10] * 7 + [0.80] * 7)
        self.assertIn("ACCELERATING", [trend for _, trend, _ in accelerating])

        decelerating = feed(ActivityClassifier(),
                            [0.80] * 7 + [0.10] * 7)
        self.assertIn("DECELERATING", [trend for _, trend, _ in decelerating])


if __name__ == "__main__":
    unittest.main()
