#!/usr/bin/env python3
"""GPS geometry regression tests; runnable with Python's standard library.

The two node modules are imported with ROS/serial dependencies replaced only
for import resolution. No node is constructed and using a stub raises, so the
tests exercise the real coordinate functions without a ROS master or hardware.
"""

import importlib.util
import math
from pathlib import Path
import sys
from types import ModuleType
import unittest
from unittest import mock


PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "src"))

from gps_module.long_range import gps_to_xy as long_range_gps_to_xy  # noqa: E402


def unavailable_dependency(*args, **kwargs):
    raise AssertionError("The coordinate test must not invoke ROS or serial APIs")


def load_node(name):
    imports = {
        "rospy": (),
        "serial": (),
        "tf2_ros": (),
        "geometry_msgs": (),
        "geometry_msgs.msg": ("PoseStamped", "TransformStamped"),
        "nav_msgs": (),
        "nav_msgs.msg": ("Odometry",),
        "sensor_msgs": (),
        "sensor_msgs.msg": ("NavSatFix", "NavSatStatus"),
        "std_msgs": (),
        "std_msgs.msg": ("Float64",),
        "tf": (),
        "tf.transformations": ("euler_from_quaternion", "quaternion_from_euler"),
    }
    stubs = {}
    for module_name, attributes in imports.items():
        module = ModuleType(module_name)
        for attribute in attributes:
            setattr(module, attribute, unavailable_dependency)
        stubs[module_name] = module
    spec = importlib.util.spec_from_file_location(
        "coordinate_test_" + name, PACKAGE_DIR / "scripts" / (name + ".py")
    )
    module = importlib.util.module_from_spec(spec)
    with mock.patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


CONVERTERS = (
    ("long_range", long_range_gps_to_xy),
    ("goal_node", load_node("gps_goal_node").gps_to_xy),
    ("localization_node", load_node("gps_localization_node").gps_to_xy),
)
METRES_PER_DEGREE = 111319.49079327358


class GpsCoordinateTest(unittest.TestCase):
    def test_nearby_point_keeps_local_enu_convention(self):
        for name, convert in CONVERTERS:
            with self.subTest(converter=name):
                x, y = convert(31.0001, 121.0001, 31.0, 121.0)
                self.assertAlmostEqual(
                    x, METRES_PER_DEGREE * 0.0001 * math.cos(math.radians(31)),
                    delta=1e-8,
                )
                self.assertAlmostEqual(y, METRES_PER_DEGREE * 0.0001, delta=1e-8)

    def test_small_longitude_delta_retains_precision(self):
        origin = 12.0
        target = origin + 2 ** -49  # One representable float step at 12 degrees.
        expected = METRES_PER_DEGREE * (target - origin)
        for name, convert in CONVERTERS:
            with self.subTest(converter=name):
                x, y = convert(0.0, target, 0.0, origin)
                self.assertAlmostEqual(x / expected, 1.0, places=14)
                self.assertEqual(y, 0.0)

    def test_antimeridian_crossing_takes_shortest_direction(self):
        for name, convert in CONVERTERS:
            for origin, target, direction in (
                (179.9999, -179.9999, 1),
                (-179.9999, 179.9999, -1),
            ):
                with self.subTest(converter=name, origin=origin):
                    x, y = convert(0.0, target, 0.0, origin)
                    self.assertAlmostEqual(x, direction * 22.263898158654716, delta=1e-7)
                    self.assertEqual(y, 0.0)

    def test_positive_and_negative_180_are_same_meridian(self):
        for name, convert in CONVERTERS:
            for origin in (-180.0, 180.0):
                for target in (-180.0, 180.0):
                    with self.subTest(converter=name, origin=origin, target=target):
                        self.assertEqual(convert(31.0, target, 31.0, origin), (0.0, 0.0))

    def test_points_adjacent_to_180_work_with_either_origin_representation(self):
        for name, convert in CONVERTERS:
            for origin in (-180.0, 180.0):
                for target, direction in ((-179.9999, 1), (179.9999, -1)):
                    with self.subTest(converter=name, origin=origin, target=target):
                        x, y = convert(0.0, target, 0.0, origin)
                        self.assertAlmostEqual(x, direction * 11.131949079327358, delta=1e-7)
                        self.assertEqual(y, 0.0)

    def test_half_world_tie_preserves_original_direction(self):
        for name, convert in CONVERTERS:
            for target in (-180.0, 180.0):
                with self.subTest(converter=name, target=target):
                    x, y = convert(0.0, target, 0.0, 0.0)
                    self.assertAlmostEqual(x, target * METRES_PER_DEGREE, delta=1e-8)
                    self.assertEqual(y, 0.0)

    def test_return_trip_negates_displacement_at_same_latitude(self):
        for name, convert in CONVERTERS:
            for latitude in (0.0, 31.0, -45.0, 89.9):
                for first, second in ((121.0, 121.0002), (179.9999, -179.9999)):
                    with self.subTest(converter=name, latitude=latitude, origin=first):
                        outward = convert(latitude, second, latitude, first)
                        homeward = convert(latitude, first, latitude, second)
                        expected = 22.263898158654716 * math.cos(math.radians(latitude))
                        self.assertAlmostEqual(outward[0], expected, delta=1e-7)
                        self.assertAlmostEqual(homeward[0], -outward[0], delta=1e-8)
                        self.assertEqual(outward[1], 0.0)
                        self.assertEqual(homeward[1], 0.0)


if __name__ == "__main__":
    unittest.main()
