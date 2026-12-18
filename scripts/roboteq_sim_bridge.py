#!/usr/bin/env python3
"""Emulate the four Roboteq wheel motor controllers for acorn_differential_drive.

The real driver communicates with Roboteq controllers:

    /roboteq_driver/{front,back}/wheels/{left,right}/cmd
    /roboteq_driver/{front,back}/wheels/{left,right}/feedback

This node translates those messages to/from the four Gazebo wheel joints:

    roboteq Command.setpoint (motor rad/s) / gear_ratio
        -> std_msgs/Float64 -> ros_gz_bridge -> gz JointController
    gz /joint_states velocity * gear_ratio
        -> roboteq Feedback.measured_velocity

The real driver waits for feedback from all four wheels before it starts, so
feedback is published continuously from node startup (zeros until joint states
arrive).
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import Float64
from sensor_msgs.msg import JointState
from roboteq_msgs.msg import Command, Feedback


# (short name, Gazebo joint, Roboteq command topic, Roboteq feedback topic,
#  ROS topic that is bridged to the Gazebo JointController)
WHEELS = (
    (
        "front_left",
        "left_front_wheel_joint",
        "/roboteq_driver/front/wheels/left/cmd",
        "/roboteq_driver/front/wheels/left/feedback",
        "/acorn/wheels/left_front/cmd_vel",
    ),
    (
        "front_right",
        "right_front_wheel_joint",
        "/roboteq_driver/front/wheels/right/cmd",
        "/roboteq_driver/front/wheels/right/feedback",
        "/acorn/wheels/right_front/cmd_vel",
    ),
    (
        "back_left",
        "left_rear_wheel_joint",
        "/roboteq_driver/back/wheels/left/cmd",
        "/roboteq_driver/back/wheels/left/feedback",
        "/acorn/wheels/left_rear/cmd_vel",
    ),
    (
        "back_right",
        "right_rear_wheel_joint",
        "/roboteq_driver/back/wheels/right/cmd",
        "/roboteq_driver/back/wheels/right/feedback",
        "/acorn/wheels/right_rear/cmd_vel",
    ),
)


class RoboteqSimBridge(Node):
    def __init__(self):
        super().__init__("roboteq_sim_bridge")

        self.gear_ratio = float(self.declare_parameter("gear_ratio", 43.0).value)
        self.feedback_rate = float(self.declare_parameter("feedback_rate", 50.0).value)
        self.command_timeout = float(self.declare_parameter("command_timeout", 0.5).value)

        if self.feedback_rate <= 0.0:
            self.feedback_rate = 50.0
        if self.command_timeout <= 0.0:
            self.command_timeout = 0.5
        if self.gear_ratio == 0.0:
            raise ValueError("gear_ratio must be non-zero")

        self.command_setpoints = {wheel[0]: 0.0 for wheel in WHEELS}
        self.last_command_time = {wheel[0]: None for wheel in WHEELS}
        self.joint_positions = {}
        self.joint_velocities = {}
        self.joint_stamp = None
        self.position_mode_warned = False

        self.wheel_publishers = {}
        self.feedback_publishers = {}

        for name, joint, cmd_topic, feedback_topic, wheel_cmd_topic in WHEELS:
            self.create_subscription(
                Command,
                cmd_topic,
                lambda msg, wheel_name=name: self.command_callback(msg, wheel_name),
                qos_profile_sensor_data,
            )
            # Reliable QoS: ros_gz_bridge subscribes to these with its default QoS.
            self.wheel_publishers[name] = self.create_publisher(Float64, wheel_cmd_topic, 10)
            self.feedback_publishers[name] = self.create_publisher(
                Feedback, feedback_topic, qos_profile_sensor_data
            )

        # ros_gz_bridge publishes /joint_states with default (reliable) QoS.
        self.create_subscription(JointState, "/joint_states", self.joint_state_callback, 10)

        self.timer = self.create_timer(1.0 / self.feedback_rate, self.timer_callback)

        self.get_logger().info(
            "Roboteq simulation bridge started (gear_ratio=%.3f, feedback_rate=%.1f Hz)"
            % (self.gear_ratio, self.feedback_rate)
        )

    def command_callback(self, msg, wheel_name):
        if msg.mode == Command.MODE_VELOCITY:
            setpoint = float(msg.setpoint)
        elif msg.mode == Command.MODE_STOPPED:
            setpoint = 0.0
        else:
            if not self.position_mode_warned:
                self.get_logger().warning(
                    "Roboteq position commands are not supported in simulation; "
                    "treating them as zero velocity."
                )
                self.position_mode_warned = True
            setpoint = 0.0

        self.command_setpoints[wheel_name] = setpoint
        self.last_command_time[wheel_name] = self.get_clock().now()

    def joint_state_callback(self, msg):
        self.joint_stamp = msg.header.stamp

        for index, joint_name in enumerate(msg.name):
            if index < len(msg.position):
                self.joint_positions[joint_name] = float(msg.position[index])
            if index < len(msg.velocity):
                self.joint_velocities[joint_name] = float(msg.velocity[index])

    def timer_callback(self):
        now = self.get_clock().now()
        header_stamp = self.joint_stamp if self.joint_stamp is not None else now.to_msg()

        for name, joint, _cmd_topic, _feedback_topic, _wheel_cmd_topic in WHEELS:
            setpoint = self.command_setpoints[name]
            last_time = self.last_command_time[name]
            if last_time is None or (now - last_time).nanoseconds * 1e-9 > self.command_timeout:
                setpoint = 0.0

            wheel_velocity = setpoint / self.gear_ratio
            self.wheel_publishers[name].publish(Float64(data=wheel_velocity))

            feedback = Feedback()
            feedback.header.stamp = header_stamp
            feedback.header.frame_id = "base_link"
            feedback.commanded_velocity = float(setpoint)
            feedback.measured_velocity = self.joint_velocities.get(joint, 0.0) * self.gear_ratio
            feedback.measured_position = self.joint_positions.get(joint, 0.0) * self.gear_ratio
            self.feedback_publishers[name].publish(feedback)


def main(args=None):
    rclpy.init(args=args)
    node = RoboteqSimBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
