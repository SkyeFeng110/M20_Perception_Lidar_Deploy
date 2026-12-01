#!/usr/bin/env python3
"""Synthetic payload test for the V11 PointCloud2 observation bridge."""

import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray


def make_cloud(stamp):
    points = []
    for row in range(21):
        x = -0.75 + 0.10 * row
        z = 0.0 if x < 0.25 else (0.10 if x < 0.55 else 0.20)
        for column in range(15):
            y = -0.70 + 0.10 * column
            for jitter in (-0.002, 0.0, 0.002):
                points.append((x + jitter, y, z))
    cloud = PointCloud2()
    cloud.header.stamp = stamp
    cloud.header.frame_id = "lidar_link"
    cloud.height = 1
    cloud.width = len(points)
    cloud.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    cloud.point_step = 12
    cloud.row_step = cloud.width * cloud.point_step
    cloud.data = b"".join(struct.pack("<fff", *point) for point in points)
    cloud.is_dense = True
    return cloud


class Harness(Node):
    def __init__(self):
        super().__init__("m20_v11_lidar_bridge_test_harness")
        reliable = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        best_effort = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.cloud_publisher = self.create_publisher(
            PointCloud2, "/LIDAR/POINTS_NX", reliable
        )
        self.imu_publisher = self.create_publisher(Imu, "/IMU", best_effort)
        self.create_subscription(
            Float32MultiArray, "/M20_V11_OBS", self.on_observation, best_effort
        )
        self.create_subscription(
            Float32MultiArray, "/M20_V11_STATUS", self.on_status, best_effort
        )
        self.observations = []
        self.statuses = []

    def on_observation(self, message):
        self.observations.append(list(message.data))

    def on_status(self, message):
        self.statuses.append(list(message.data))

    def publish_inputs(self):
        now = self.get_clock().now().to_msg()
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = "base_link"
        imu.orientation.w = 1.0
        self.imu_publisher.publish(imu)
        self.cloud_publisher.publish(make_cloud(now))


def main():
    rclpy.init()
    node = Harness()
    start = time.monotonic()
    next_publish = start + 0.5
    while time.monotonic() - start < 4.0:
        now = time.monotonic()
        if now >= next_publish:
            node.publish_inputs()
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
    if len(feature) != 6:
        raise SystemExit(f"FAIL: V11 feature length={len(feature)}")
    expected = [1.0, 0.10, 0.20, 1.0, 0.10, 0.50]
    for actual, wanted in zip(feature, expected):
        if abs(actual - wanted) > 0.011:
            raise SystemExit(f"FAIL: feature={feature}, expected={expected}")
    print(f"PASS: ready={len(ready)} observations={len(node.observations)} feature={feature}")


if __name__ == "__main__":
    main()
