import math
import unittest

from orientation import BowOrientation, Orientation


def transform(q, v):
    w, x, y, z = q
    a, b, c = v
    return (
        (1 - 2 * (y*y + z*z)) * a + 2 * (x*y - w*z) * b + 2 * (x*z + w*y) * c,
        2 * (x*y + w*z) * a + (1 - 2 * (x*x + z*z)) * b + 2 * (y*z - w*x) * c,
        2 * (x*z - w*y) * a + 2 * (y*z + w*x) * b + (1 - 2 * (x*x + y*y)) * c,
    )


class OrientationTests(unittest.TestCase):
    def assertVectorClose(self, actual, expected, places=6):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b, places=places)

    def test_initial_pose_uses_specific_force_as_up_including_upside_down(self):
        for accel in ((0, 1, 0), (0, 0, 1), (0, 0, -1), (.2, -.1, -.975)):
            with self.subTest(acceleration=accel):
                orientation = Orientation()
                q = orientation.update(0, accel, (0, 0, 0))
                self.assertAlmostEqual(math.hypot(*q), 1)
                self.assertVectorClose(transform(q, accel), (0, 0, math.hypot(*accel)))
        self.assertIsNone(Orientation().update(0, (0, 0, 0), (0, 0, 0)))

    def test_gyro_integrates_using_irregular_sample_clock(self):
        orientation = Orientation()
        orientation.update(0, (0, 0, 1), (0, 0, 90))
        stamp = 0
        for interval in (287, 413, 251, 449) * 714:
            stamp += interval
            orientation.update(stamp, (0, 0, 1), (0, 0, 90))
        q = orientation.update(1_005_000, (0, 0, 1), (0, 0, 90))
        angle = math.radians(90 * 1.005)
        self.assertVectorClose(transform(q, (1, 0, 0)), (math.cos(angle), math.sin(angle), 0))

    def test_motion_rejects_unreliable_acceleration_then_converges_on_gravity(self):
        orientation = Orientation()
        orientation.update(0, (0, 0, 1), (0, 0, 0))
        for stamp in range(5000, 1_000_001, 5000):
            orientation.update(stamp, (2, 0, 1), (0, 0, 0))
        self.assertVectorClose(orientation.quaternion, (1, 0, 0, 0))
        accel = (.5, 0, math.sqrt(.75))
        for stamp in range(1_005_000, 7_000_001, 5000):
            orientation.update(stamp, accel, (0, 0, 0))
        self.assertVectorClose(transform(orientation.quaternion, accel), (0, 0, 1), places=3)

    def test_segment_change_retains_pose_without_integrating_across_gap(self):
        orientation = Orientation()
        orientation.update(50_000, (0, 0, 1), (0, 0, 600), segment=4)
        pose = orientation.update(55_000, (0, 0, 1), (0, 0, 600), segment=4)
        self.assertEqual(orientation.update(1_000, (0, 0, 1), (0, 0, 600), segment=5), pose)
        self.assertEqual(orientation.update(1_000, (0, 0, 1), (0, 0, 600), segment=5), pose)
        self.assertEqual(orientation.update(6_000, (0, 0, 1), (float('nan'), 0, 0), segment=5), pose)
        new = orientation.update(11_000, (float('nan'), 0, 1), (0, 0, 600), segment=5)
        self.assertVectorClose(transform(new, (1, 0, 0)),
                               (math.cos(math.radians(6)), math.sin(math.radians(6)), 0))
        # A long gap in a timestamp segment starts a new pose from gravity.
        self.assertEqual(orientation.update(200_000, (0, 0, 1), (0, 0, 600), segment=5), (1, 0, 0, 0))
        orientation.reset()
        self.assertIsNone(orientation.quaternion)

    def test_bow_initial_heading_points_tip_left_and_keeps_gravity_down(self):
        for acceleration in ((0, 0, -1), (.2, .3, math.sqrt(.87)), (0, 1, 0)):
            with self.subTest(acceleration=acceleration):
                orientation = BowOrientation()
                orientation.update(0, acceleration, (0, 0, 0))
                pose = orientation.viewer_quaternion
                self.assertVectorClose(transform(pose, acceleration), (0, 0, -1))
                self.assertVectorClose(transform(pose, (0, 1, 0)),
                                       (0, math.sqrt(1 - acceleration[1]**2), -acceleration[1]))
