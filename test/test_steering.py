#!/usr/bin/env python3
"""Regression tests for simulated robot wheel/steering calibration."""
import re
from pathlib import Path
import unittest

REPO = Path(__file__).resolve().parents[1]
LAUNCH_FILE = REPO / "launch" / "acorn_race_track.launch.py"


def _launch_arg(text, name):
    match = re.search(
        r'arg\(\s*"' + re.escape(name) + r'"\s*,\s*"([^"]+)"', text)
    if match is None:
        raise AssertionError(f"launch argument {name!r} not found")
    return match.group(1)


class SteeringCalibrationTest(unittest.TestCase):
    def test_launch_matches_robot_geometry_and_skid_turning(self):
        text = LAUNCH_FILE.read_text(encoding="utf-8")
        # Physical wheel radius/axle length from acorn.urdf.xacro.
        self.assertAlmostEqual(
            float(_launch_arg(text, "wheel_radius")), 0.13, places=6)
        self.assertAlmostEqual(
            float(_launch_arg(text, "axis_length")), 0.35, places=6)
        adaptation = float(_launch_arg(text, "turning_adaptation"))
        self.assertGreater(adaptation, 0.85)
        self.assertLess(adaptation, 1.00)

    def test_launch_uses_expected_simulation_calibration(self):
        text = LAUNCH_FILE.read_text(encoding="utf-8")
        values = tuple(float(_launch_arg(text, name)) for name in (
            "wheel_radius", "axis_length", "turning_adaptation"))
        self.assertEqual(values, (0.13, 0.35, 0.94))

    def test_generated_wheel_collisions_are_smooth_spheres(self):
        import sys
        import xml.etree.ElementTree as ET
        sys.path.insert(0, str(REPO / "scripts"))
        import generate_acorn_sdf as gas
        root = ET.fromstring(
            '<model><link name="left_front_wheel_link"><collision>'
            '<geometry><cylinder><radius>0.13</radius>'
            '<length>0.08</length></cylinder></geometry></collision>'
            '</link><link name="base_link"><collision><geometry>'
            '<box><size>1 1 1</size></box></geometry></collision></link>'
            '</model>')
        self.assertEqual(gas.make_wheel_collisions_spherical(root), 1)
        sphere = root.find('.//sphere/radius')
        self.assertIsNotNone(sphere)
        self.assertEqual(sphere.text, "0.13")
        self.assertIsNone(root.find('.//cylinder'))
        self.assertIsNotNone(root.find('.//box'))


if __name__ == "__main__":
    unittest.main()
