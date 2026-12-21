#!/usr/bin/env python3
"""Optional headless Gazebo steering regression tests for both environments.

Run from a shell with ROS 2 and the built acorn_maize_racer_gazebo workspace sourced:
    python3 test/test_steering_sim.py -v
"""
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import tempfile
import time
import unittest

import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState

try:
    import gz.transport as gz_transport
    from gz.msgs import pose_v_pb2
except ImportError:
    try:
        import ignition.transport as gz_transport
        from ignition.msgs import pose_v_pb2
    except ImportError:
        gz_transport = None
        pose_v_pb2 = None

REPO = Path(__file__).resolve().parents[1]
PACKAGE = "acorn_maize_racer_gazebo"
WHEEL_RADIUS = 0.13


def _yaw(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y),
                      1.0 - 2.0 * (y * y + z * z))


def _wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class LaunchSession:
    def __init__(self, log_path, launch_file, extra_args):
        self.log_path = Path(log_path)
        self.launch_file = launch_file
        self.extra_args = extra_args
        self.proc = None
        self.env = None

    def __enter__(self):
        self.env = os.environ.copy()
        self.env["ROS_DOMAIN_ID"] = str(180 + os.getpid() % 50)
        self.env["GZ_PARTITION"] = f"acorn_steer_test_{os.getpid()}_{id(self)}"
        cfg = yaml.safe_load(
            (REPO / "config" / "sim.yaml").read_text(encoding="utf-8"))
        cfg["gui"] = False
        cfg["rviz"] = False
        for item in self.extra_args:
            key, value = item.split(":=", 1)
            cfg[key] = yaml.safe_load(value)
        config_path = self.log_path.with_suffix(".sim.yaml")
        config_path.write_text(
            yaml.safe_dump(cfg, sort_keys=False), encoding="utf-8")
        cmd = [
            "ros2", "launch", PACKAGE, self.launch_file,
            f"sim_config:={config_path}",
        ]
        self.log_file = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            cmd, stdout=self.log_file, stderr=subprocess.STDOUT,
            env=self.env, start_new_session=True)
        deadline = time.monotonic() + 40.0
        while time.monotonic() < deadline:
            if "AcornDifferentialDriver started" in self.text():
                return self
            if self.proc.poll() is not None:
                break
            time.sleep(0.1)
        raise AssertionError(
            "timed out waiting for driver; log tail:\n" +
            "\n".join(self.text().splitlines()[-40:]))

    def __exit__(self, *_exc):
        if self.proc is not None:
            try:
                os.killpg(os.getpgid(self.proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(self.proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=5)
        self.log_file.close()

    def text(self):
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""


class SteeringRunner:
    def __init__(self, session):
        self.session = session
        for key in ("ROS_DOMAIN_ID", "GZ_PARTITION"):
            os.environ[key] = session.env[key]
        rclpy.init()
        self.node = Node("acorn_steering_test")
        self.actual = None
        self.actual_quat = None
        self.odom = None
        self.odom_twist = None
        self.joint_velocity = {}
        self.pub = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.node.create_subscription(Odometry, "/odom", self._odom_cb, 10)
        self.node.create_subscription(
            JointState, "/joint_states", self._joint_cb, 10)
        self.gz_node = None
        if gz_transport is not None:
            self.gz_node = gz_transport.Node()
            self.gz_node.subscribe(
                pose_v_pb2.Pose_V, "/world/acorn/pose/info", self._pose_cb)

    def _pose_cb(self, msg):
        for pose in msg.pose:
            if pose.name == "acorn":
                q = pose.orientation
                self.actual = (
                    pose.position.x, pose.position.y,
                    _yaw(q.x, q.y, q.z, q.w))
                self.actual_quat = (q.x, q.y, q.z, q.w)

    def _odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.odom = (p.x, p.y, _yaw(q.x, q.y, q.z, q.w))
        self.odom_twist = (msg.twist.twist.linear.x,
                           msg.twist.twist.angular.z)

    def _joint_cb(self, msg):
        self.joint_velocity = {
            name: (msg.velocity[i] if i < len(msg.velocity) else 0.0)
            for i, name in enumerate(msg.name)}

    def sample_command(self, linear, angular, duration):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        end = time.monotonic() + duration
        max_odom_linear = 0.0
        max_wheel_speed = 0.0
        while time.monotonic() < end:
            self.pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.005)
            if self.odom_twist is not None:
                max_odom_linear = max(
                    max_odom_linear, abs(self.odom_twist[0]))
            if self.joint_velocity:
                max_wheel_speed = max(
                    max_wheel_speed,
                    max(abs(v) for v in self.joint_velocity.values())
                    * WHEEL_RADIUS)
        return max_odom_linear, max_wheel_speed

    def spin(self, duration):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def send(self, linear, angular, duration):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self.pub.publish(msg)
            rclpy.spin_once(self.node, timeout_sec=0.005)

    def stop(self, duration=0.5):
        self.send(0.0, 0.0, duration)

    def turn(self, angular, duration=2.0):
        self.stop()
        self.spin(0.2)
        start_actual = self.actual
        start_odom = self.odom
        self.send(0.0, angular, duration)
        self.stop()
        actual = None
        if self.actual is not None and start_actual is not None:
            actual = _wrap(self.actual[2] - start_actual[2])
        odom = _wrap(self.odom[2] - start_odom[2])
        return actual, odom

    def close(self):
        try:
            self.pub.publish(Twist())
            rclpy.spin_once(self.node, timeout_sec=0.05)
        finally:
            self.node.destroy_node()
            rclpy.shutdown()


class SteeringSimTest(unittest.TestCase):
    def setUp(self):
        if shutil.which("ros2") is None or not (
                shutil.which("gz") or shutil.which("ign")):
            self.skipTest("ROS 2 / Gazebo are not available in this shell")
        if not (os.environ.get("AMENT_PREFIX_PATH") or "").strip():
            self.skipTest("source the built workspace before running this test")
        self.tmp = Path(tempfile.mkdtemp(prefix="acorn_steer_sim_"))

    def tearDown(self):
        shutil.rmtree(self.tmp, ignore_errors=True)

    def _check_turns(self, launch_file, args):
        log = self.tmp / f"{launch_file}.log"
        with LaunchSession(log, launch_file, args) as session:
            runner = SteeringRunner(session)
            try:
                runner.spin(2.0)
                left, left_odom = runner.turn(0.8)
                right, right_odom = runner.turn(-0.8)
            finally:
                runner.close()
        if left is not None:
            self.assertAlmostEqual(left, 1.6, delta=0.35)
        if right is not None:
            self.assertAlmostEqual(right, -1.6, delta=0.35)
        self.assertAlmostEqual(left_odom, 1.6, delta=0.25)
        self.assertAlmostEqual(right_odom, -1.6, delta=0.25)
        if left is not None:
            self.assertLess(abs(left - left_odom), 0.35)
        if right is not None:
            self.assertLess(abs(right - right_odom), 0.35)

    def test_race_track_turns_match_command_and_odometry(self):
        self._check_turns("acorn_race_track.launch.py", [
            "race_cache_dir:=" + str(self.tmp / "race"),
            "track_length:=80", "track_width:=1.0",
            "track_curve_density:=1.0", "track_lead_in:=0.5",
            "spawn_back:=0.5", "terrain_amplitude:=5.0",
            "terrain_wavelength:=70.0", "terrain_resolution:=2.0",
            "border_rows:=1", "border_spacing:=5.0",
            "border_physics_mode:=visual", "num_trees:=0",
            "num_flags:=0", "num_pavilions:=0", "num_spectators:=0",
            "num_dynamic_spectators:=0", "num_bushes:=0",
            "num_rocks:=0", "num_grass:=0", "num_hay_bales:=0",
            "num_sheep:=0",
        ])

    def test_cmd_vel_speed_is_capped_at_three_mps(self):
        log = self.tmp / "speed_cap.log"
        args = [
            "race_cache_dir:=" + str(self.tmp / "race_speed"),
            "track_length:=80", "track_width:=4.0",
            "track_curve_count:=2", "track_curve_angle_deg:=5",
            "track_lead_in:=0.5", "spawn_back:=0.5",
            "terrain_amplitude:=0.0", "terrain_resolution:=4.0",
            "border_rows:=0", "max_speed:=10.0",
            "border_physics_mode:=visual", "num_trees:=0",
            "num_flags:=0", "num_pavilions:=0", "num_spectators:=0",
            "num_dynamic_spectators:=0", "num_bushes:=0",
            "num_rocks:=0", "num_grass:=0", "num_hay_bales:=0",
        ]
        with LaunchSession(log, "acorn_race_track.launch.py", args) as session:
            runner = SteeringRunner(session)
            try:
                runner.spin(2.0)
                odom_linear, wheel_speed = runner.sample_command(
                    10.0, 0.0, 1.2)
                self.assertLessEqual(odom_linear, 3.05)
                self.assertGreater(odom_linear, 2.5)
                self.assertLessEqual(wheel_speed, 3.05)
                runner.stop()
                runner.spin(0.2)
                odom_linear, wheel_speed = runner.sample_command(
                    10.0, 3.0, 1.2)
                self.assertLessEqual(odom_linear, 3.05)
                self.assertLessEqual(wheel_speed, 3.05)
            finally:
                runner.close()


if __name__ == "__main__":
    unittest.main()
