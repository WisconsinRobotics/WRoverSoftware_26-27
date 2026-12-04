import math
import unittest
from unittest.mock import Mock

import rclpy
from geometry_msgs.msg import Point, Pose2D
from rclpy.time import Time
from std_msgs.msg import Int32

from wr_nav.geopos import wrap_degrees
from wr_nav.navigation import (
    Nav,
    NavMode,
    clamp,
    has_timed_out,
    normalize_angle,
)


class NavigationBasicTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.nav = Nav()
        self.nav.publish_drive_helper = Mock()

    def tearDown(self):
        self.nav.destroy_node()

    def test_clamp(self):
        self.assertEqual(clamp(-2, -1, 1), -1)
        self.assertEqual(clamp(0, -1, 1), 0)
        self.assertEqual(clamp(2, -1, 1), 1)

    def test_radians_wrap(self):
        self.assertAlmostEqual(normalize_angle(math.tau + 0.2), 0.2)
        self.assertAlmostEqual(normalize_angle(-math.tau - 0.2), -0.2)
        self.assertAlmostEqual(normalize_angle(math.pi), math.pi)
        self.assertAlmostEqual(normalize_angle(-math.pi), -math.pi)

    def test_degrees_wrap(self):
        self.assertAlmostEqual(wrap_degrees(360 + 0.2), 0.2)
        self.assertAlmostEqual(wrap_degrees(-360 - 0.2), -0.2)
        self.assertEqual(wrap_degrees(180), -180)
        self.assertEqual(wrap_degrees(-180), -180)

    def test_timeout(self):
        now = Time(seconds=2)
        self.assertTrue(has_timed_out(None, 1, now))
        self.assertTrue(has_timed_out(Time(seconds=0), 1, now))
        self.assertFalse(has_timed_out(Time(seconds=1), 1, now))

    def test_stop_mode(self):
        self.nav.main_timer_callback()
        self.nav.publish_drive_helper.assert_called_once_with(0.0, 0.0, 0.0)

    def test_missing_pose_stops_traversal(self):
        self.nav.change_mode(NavMode.TRAVERSAL)
        self.nav.main_timer_callback()
        self.nav.publish_drive_helper.assert_called_once_with(0.0, 0.0, 0.0)

    def test_reaching_gnss_target_stops(self):
        self.nav.pose_callback(Pose2D(x=43.0, y=-89.0, theta=0.0))
        self.nav.traversal_target_callback(Point(x=43.0, y=-89.0))
        self.nav.change_mode(NavMode.TRAVERSAL)
        self.nav.main_timer_callback()
        self.nav.publish_drive_helper.assert_called_once_with(0.0, 0.0, 0.0)

    def test_unknown_mode_is_ignored(self):
        self.nav.nav_mode_callback(Int32(data=999))
        self.assertEqual(self.nav.mode, NavMode.STOP)


if __name__ == "__main__":
    unittest.main()
