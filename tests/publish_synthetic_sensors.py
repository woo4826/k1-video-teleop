#!/usr/bin/env python3
"""Publish IMU and XYZ fixtures in an isolated ROS domain for a receiver smoke test."""

import struct
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField


def main():
    rclpy.init()
    node = rclpy.create_node("synthetic_ipad_fixture")
    imu_publisher = node.create_publisher(Imu, "/conduit/imu", qos_profile_sensor_data)
    cloud_publisher = node.create_publisher(PointCloud2, "/conduit/points", qos_profile_sensor_data)

    imu = Imu()
    imu.header.frame_id = "synthetic_imu"
    imu.linear_acceleration.z = 9.81
    cloud = PointCloud2(
        width=1,
        height=1,
        fields=[PointField(name=axis, offset=index * 4, datatype=PointField.FLOAT32, count=1)
                for index, axis in enumerate("xyz")],
        point_step=12,
        row_step=12,
        data=struct.pack("<fff", 0.25, -0.5, 1.0),
        is_dense=True,
    )
    cloud.header.frame_id = "synthetic_cloud"

    def publish():
        stamp = node.get_clock().now().to_msg()
        imu.header.stamp = stamp
        cloud.header.stamp = stamp
        imu_publisher.publish(imu)
        cloud_publisher.publish(cloud)

    node.create_timer(0.1, publish)
    deadline = time.monotonic() + 5
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
