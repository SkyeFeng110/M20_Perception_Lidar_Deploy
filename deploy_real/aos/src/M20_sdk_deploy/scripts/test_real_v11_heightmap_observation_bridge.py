#!/usr/bin/env python3
"""Synthetic ROS payload test for the V11 PGTT heightmap-to-6D bridge."""

import argparse
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray


def make_grid():
    values = []
    for row in range(21):
        z = 0.20 if row <= 6 else (0.10 if row <= 9 else 0.0)
        values.extend([z] * 15)
    return values


class Harness(Node):
    def __init__(self, message_type):
        super().__init__("m20_v11_heightmap_bridge_test_harness")
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.message_type = message_type
        if message_type == "image":
            self.publisher = self.create_publisher(Image, "/test/terrain_21x15", qos)
        elif message_type == "pointcloud2":
            self.publisher = self.create_publisher(
                PointCloud2, "/test/terrain_21x15", qos
            )
        else:
            self.publisher = self.create_publisher(
                Float32MultiArray, "/test/terrain_21x15", qos
            )
        self.create_subscription(
            Float32MultiArray, "/M20_V11_OBS", self.on_observation, output_qos
        )
        self.create_subscription(
            Float32MultiArray, "/M20_V11_STATUS", self.on_status, output_qos
        )
        self.observations = []
        self.statuses = []

    def on_observation(self, message):
        self.observations.append(list(message.data))

    def on_status(self, message):
        self.statuses.append(list(message.data))

    def publish_grid(self):
        values = make_grid()
        if self.message_type == "image":
            message = Image()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "base_yaw"
            message.height = 21
            message.width = 15
            message.encoding = "32FC1"
            message.is_bigendian = False
            message.step = 15 * 4
            message.data = struct.pack("<315f", *values)
        elif self.message_type == "pointcloud2":
            message = PointCloud2()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = "base_link_dog"
            message.height = 21
            message.width = 15
            message.fields = [
                PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            message.is_bigendian = False
            message.point_step = 12
            message.row_step = message.point_step * message.width
            message.is_dense = True
            points = []
            for row in range(21):
                x = 1.25 - 0.10 * row
                for column in range(15):
                    y = 0.70 - 0.10 * column
                    points.extend((x, y, values[row * 15 + column]))
            message.data = struct.pack("<945f", *points)
        else:
            message = Float32MultiArray()
            message.data = values
        self.publisher.publish(message)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--message-type",
        choices=("image", "float32_multi_array", "pointcloud2"),
        required=True,
    )
    parser.add_argument("--duration", type=float, default=4.0)
    args = parser.parse_args()

    rclpy.init()
    node = Harness(args.message_type)
    start = time.monotonic()
    next_publish = start + 0.5
    while time.monotonic() - start < args.duration:
        now = time.monotonic()
        if now >= next_publish:
            node.publish_grid()
            next_publish += 0.10
        rclpy.spin_once(node, timeout_sec=0.01)
    node.destroy_node()
    rclpy.shutdown()

    ready = [status for status in node.statuses if len(status) == 6 and status[0] > 0.5]
    if len(ready) < 20:
        raise SystemExit(f"FAIL: only {len(ready)} ready status samples")
    if not node.observations:
        raise SystemExit("FAIL: no /M20_V11_OBS payload")
    feature = node.observations[-1]
    expected = [1.0, 0.10, 0.30, 1.0, 0.10, 0.60]
    if len(feature) != 6 or any(abs(a - b) > 0.011 for a, b in zip(feature, expected)):
        raise SystemExit(f"FAIL: feature={feature}, expected={expected}")
    print(
        f"PASS: type={args.message_type} ready={len(ready)} "
        f"observations={len(node.observations)} feature={feature}"
    )


if __name__ == "__main__":
    main()
