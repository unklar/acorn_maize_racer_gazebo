#!/usr/bin/env python3
"""Tests for validated team lidar/camera sensor configuration."""
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
WORKSPACE = REPO.parents[1]
GENERATOR = REPO / "scripts" / "generate_acorn_sdf.py"
XACRO = REPO / "urdf" / "acorn_gazebo.urdf.xacro"


def run_generator(tmp, config_text=None):
    config_path = tmp / "sensors.yaml"
    if config_text is not None:
        config_path.write_text(config_text, encoding="utf-8")
    sdf_path = tmp / "robot.sdf"
    urdf_path = tmp / "robot.urdf"
    cmd = [
        sys.executable, str(GENERATOR), str(XACRO),
        str(sdf_path), str(urdf_path),
        "--lidar-backend", "embree",
        "--camera-rate", "10.0", "--camera-scale", "0.5",
    ]
    if config_text is not None:
        cmd.extend(["--sensor-config", str(config_path)])
    env = os.environ.copy()
    prefixes = []
    package_prefix = WORKSPACE / "install" / REPO.name
    if package_prefix.is_dir():
        prefixes.append(str(package_prefix))
    elif (WORKSPACE / "install").is_dir():
        prefixes.append(str(WORKSPACE / "install"))
    if prefixes:
        env["AMENT_PREFIX_PATH"] = os.pathsep.join(
            prefixes + [env.get("AMENT_PREFIX_PATH", "")])
    proc = subprocess.run(cmd, capture_output=True, text=True, env=env)
    return proc, sdf_path, urdf_path


class SensorConfigTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="acorn_sensor_cfg_"))

    def test_cameras_are_disabled_by_default(self):
        proc, sdf_path, urdf_path = run_generator(self.tmp)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

        urdf = ET.parse(urdf_path).getroot()
        camera_names = [
            el.get("name", "") for el in urdf
            if el.tag in ("link", "joint")
        ]
        self.assertFalse(any(
            name.startswith(("camera_left", "camera_right",
                             "realsense_left", "realsense_right"))
            for name in camera_names))

        sdf = ET.parse(sdf_path).getroot()
        sensors = {s.get("name"): s for s in sdf.iter("sensor")}
        self.assertFalse(any(name.startswith("camera_") for name in sensors))
        self.assertIn("os_sensor_rmagine", sensors)
        sdf_text = sdf_path.read_text(encoding="utf-8")
        self.assertNotIn("camera_left", sdf_text)
        self.assertNotIn("camera_right", sdf_text)
        self.assertNotIn("realsense_left", sdf_text)
        self.assertNotIn("realsense_right", sdf_text)

    def test_camera_stays_disabled_unless_enabled_true(self):
        config = """
cameras:
  left:
    position: {x: 0.0, y: 0.20, z: 0.38}
"""
        proc, sdf_path, _ = run_generator(self.tmp, config)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)
        sdf = ET.parse(sdf_path).getroot()
        sensors = {s.get("name"): s for s in sdf.iter("sensor")}
        self.assertFalse(any(name.startswith("camera_") for name in sensors))

    def test_custom_sensor_config_updates_robot(self):
        config = """
lidar:
  vertical_lines: 16
  position: {x: 0.10, y: -0.05, z: 0.48}
  rpy: {roll: 0.1, pitch: 0.2, yaw: 0.3}
cameras:
  left:
    enabled: true
    position: {x: 0.20, y: 0.15, z: 0.35}
    rpy: {roll: 0.0, pitch: 0.1, yaw: 1.0}
  right:
    enabled: false
"""
        proc, sdf_path, urdf_path = run_generator(self.tmp, config)
        self.assertEqual(proc.returncode, 0, proc.stdout + proc.stderr)

        urdf = ET.parse(urdf_path).getroot()
        joints = {j.get("name"): j for j in urdf.findall("joint")}
        lidar_origin = joints["base_link_ouster_joint"].find("origin")
        xyz = [float(v) for v in lidar_origin.get("xyz").split()]
        rpy = [float(v) for v in lidar_origin.get("rpy").split()]
        self.assertAlmostEqual(xyz[0], 0.10, places=5)
        self.assertAlmostEqual(xyz[1], -0.05, places=5)
        # Position is specified relative to base_footprint; base_link is 0.145 m up.
        self.assertAlmostEqual(xyz[2], 0.335, places=5)
        for actual, expected in zip(rpy, (0.1, 0.2, 0.3)):
            self.assertAlmostEqual(actual, expected, places=5)

        left_origin = joints["camera_left_base_to_base_joint"].find("origin")
        left_xyz = [float(v) for v in left_origin.get("xyz").split()]
        left_rpy = [float(v) for v in left_origin.get("rpy").split()]
        for actual, expected in zip(left_xyz, (0.20, 0.15, 0.35)):
            self.assertAlmostEqual(actual, expected, places=5)
        for actual, expected in zip(left_rpy, (0.0, 0.1, 1.0)):
            self.assertAlmostEqual(actual, expected, places=5)

        self.assertNotIn("camera_right_base_to_base_joint", joints)
        self.assertFalse(any(
            l.get("name", "").startswith(("camera_right", "realsense_right"))
            for l in urdf.findall("link")))

        sdf = ET.parse(sdf_path).getroot()
        sensors = {s.get("name"): s for s in sdf.iter("sensor")}
        rmagine = sensors["os_sensor_rmagine"]
        vertical = rmagine.find("./lidar/scan/vertical")
        self.assertEqual(vertical.findtext("samples"), "16")
        expected_increment = math.radians(45.0) / 15.0
        self.assertAlmostEqual(
            float(vertical.findtext("increment")), expected_increment, places=5)
        self.assertIn("camera_left_rgbd", sensors)
        self.assertIn("camera_left_depth", sensors)
        self.assertNotIn("camera_right_rgbd", sensors)
        self.assertNotIn("camera_right_depth", sensors)

    def test_invalid_sensor_configs_are_rejected(self):
        cases = [
            ("lidar:\n  vertical_lines: 12\n",
             "vertical_lines"),
            ("lidar:\n  position: {x: 0.0, y: 0.0, z: 0.60}\n",
             "lidar"),
            ("cameras:\n  left:\n    position: {x: 0.50, y: 0.0, z: 0.30}\n",
             "camera"),
            ("lidar:\n  range_max: 500\n",
             "unknown"),
        ]
        for index, (config, needle) in enumerate(cases):
            sub = self.tmp / f"invalid_{index}"
            sub.mkdir()
            proc, _, _ = run_generator(sub, config)
            self.assertNotEqual(proc.returncode, 0, config)
            output = (proc.stdout + proc.stderr).lower()
            self.assertIn(needle.lower(), output)


if __name__ == "__main__":
    unittest.main()
