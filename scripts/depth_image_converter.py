#!/usr/bin/env python3
"""Convert Gazebo 32FC1 depth images (metres) to RealSense-style 16UC1 (mm).

Gazebo RGBD/depth cameras publish R_FLOAT32 depth images.  The real RealSense
driver publishes depth as 16UC1 in millimetres, with 0 marking invalid pixels.

This node subscribes to the bridged Gazebo depth images, converts them, and
publishes the exact real-robot topic names and encodings:

    /camera/<side>/depth/image_rect_raw
    /camera/<side>/aligned_depth_to_color/image_raw

The *aligned* input comes from the 69 deg RGBD sensor (already aligned to the
colour frame).  The *raw* input comes from the 87 deg depth camera.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthImageConverter(Node):
    def __init__(self):
        super().__init__("depth_image_converter")

        self.scale = float(self.declare_parameter("scale", 1000.0).value)
        self.camera_names = list(
            self.declare_parameter("camera_names", ["left", "right"]).value
        )

        self.output_publishers = {}
        self.subscriptions_by_input = []

        for side in self.camera_names:
            streams = (
                (
                    "/camera/{}/aligned_depth_to_color/image_raw_32f".format(side),
                    "/camera/{}/aligned_depth_to_color/image_raw".format(side),
                ),
                (
                    "/camera/{}/depth/image_raw_32f".format(side),
                    "/camera/{}/depth/image_rect_raw".format(side),
                ),
            )
            for input_topic, output_topic in streams:
                # Reliable output so RViz's default depth-image display and other
                # default-QoS subscribers receive it. A reliable publisher is
                # still compatible with best-effort sensor subscribers.
                publisher = self.create_publisher(Image, output_topic, 10)
                self.output_publishers[input_topic] = publisher
                self.subscriptions_by_input.append(
                    self.create_subscription(
                        Image,
                        input_topic,
                        lambda msg, topic=input_topic: self.image_callback(msg, topic),
                        qos_profile_sensor_data,
                    )
                )

        self.get_logger().info(
            "Depth converter started for cameras %s (scale=%.1f)"
            % (self.camera_names, self.scale)
        )

    def image_callback(self, msg, input_topic):
        if msg.encoding not in ("32FC1", "32FC1 "):
            self.get_logger().warning(
                "Ignoring depth image on %s with encoding %s (expected 32FC1)"
                % (input_topic, msg.encoding)
            )
            return

        width = int(msg.width)
        height = int(msg.height)
        if width <= 0 or height <= 0:
            return

        dtype = np.dtype(">f4") if msg.is_bigendian else np.dtype("<f4")
        row_bytes = width * dtype.itemsize

        if msg.step == row_bytes:
            depth = np.frombuffer(msg.data, dtype=dtype).reshape(height, width)
        else:
            depth = np.ndarray(
                shape=(height, width),
                dtype=dtype,
                buffer=msg.data,
                strides=(msg.step, dtype.itemsize),
            )

        # Invalid/out-of-range values become 0, matching RealSense convention.
        depth = np.nan_to_num(depth, nan=0.0, posinf=0.0, neginf=0.0)
        millimetres = np.clip(depth * self.scale, 0.0, 65535.0).astype(np.uint16)

        out = Image()
        out.header = msg.header
        out.height = height
        out.width = width
        out.encoding = "16UC1"
        out.is_bigendian = 0
        out.step = width * 2
        out.data = millimetres.tobytes()

        self.output_publishers[input_topic].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = DepthImageConverter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
