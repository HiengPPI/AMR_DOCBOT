import math
import unittest

from smart_agv.wheel_odometry import WheelPose


class TestWheelPose(unittest.TestCase):
    def setUp(self):
        self.pose = WheelPose(0.25)

    def move(self, v, w):
        for i in range(11):
            self.pose.update(i * 100000000, [0, 0, 0, 0, v, w])

    def test_straight(self):
        self.move(0.1, 0)
        self.assertAlmostEqual(self.pose.x, 0.1)
        self.assertEqual(self.pose.y, 0)

    def test_rotation(self):
        self.move(0, -0.2)
        self.assertAlmostEqual(self.pose.yaw, -0.2)
        self.assertEqual(self.pose.x, 0)

    def test_arc(self):
        self.move(0.1, 0.2)
        self.assertAlmostEqual(self.pose.x, 0.5 * math.sin(0.2))
        self.assertAlmostEqual(self.pose.y, 0.5 * (1 - math.cos(0.2)))

    def test_gaps_and_invalid_samples(self):
        data = [0, 0, 0, 0, 0.1, 0]
        self.pose.update(0, data)
        self.pose.update(1000000000, data)
        self.assertFalse(self.pose.update(900000000, data))
        self.assertFalse(self.pose.update(950000000, [math.nan] * 6))
        self.pose.update(1000000000, data)
        self.assertFalse(self.pose.update(1050000000, []))
        self.assertEqual(self.pose.x, 0)

    def test_independent_wheels_and_feedback_gap(self):
        data = [-2., 2., -.15, .15, 0., .3]
        for stamp in (0, 100000000, 1000000000):
            self.pose.update(stamp, data)
        self.assertEqual(self.pose.angles, [-.2, .2])
        self.assertAlmostEqual(self.pose.yaw, .03)
