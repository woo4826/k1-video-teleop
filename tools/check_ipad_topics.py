#!/usr/bin/env python3
"""Check Conduit sensor payloads without saving sensor contents."""

import argparse
from dataclasses import asdict, dataclass
import json
import math
import struct
import time


def imu_error(message):
    acceleration = message.linear_acceleration
    rotation = message.angular_velocity
    axes = (acceleration.x, acceleration.y, acceleration.z, rotation.x, rotation.y, rotation.z)
    return None if all(map(math.isfinite, axes)) else "non-finite IMU axis"


def cloud_error(message):
    width, height = message.width, message.height
    point_step, row_step = message.point_step, message.row_step
    data = memoryview(message.data)
    if not all((width, height, point_step)) or row_step < width * point_step:
        return "invalid cloud dimensions or stride"
    if len(data) != row_step * height:
        return "cloud payload length does not match row_step * height"

    fields = {field.name: field for field in message.fields}
    # sensor_msgs/msg/PointField.FLOAT32 = 7.
    xyz = [fields.get(axis) for axis in "xyz"]
    if any(field is None or field.datatype != 7 or field.count != 1
           or not 0 <= field.offset <= point_step - 4 for field in xyz):
        return "cloud requires scalar float32 x, y and z fields"

    read_float = struct.Struct(">f" if message.is_bigendian else "<f").unpack_from
    point_count = width * height
    sample_count = min(point_count, 256)
    for sample in range(sample_count):
        index = sample * (point_count - 1) // max(1, sample_count - 1)
        row, column = divmod(index, width)
        offset = row * row_step + column * point_step
        position = [read_float(data, offset + field.offset)[0] for field in xyz]
        if all(map(math.isfinite, position)) and any(position):
            return None
    return "sampled cloud points had no finite nonzero XYZ"


@dataclass
class TopicEvidence:
    message_type: str
    minimum: int
    received: int = 0
    valid: int = 0
    first_stamp_ns: int = 0
    latest_stamp_ns: int = 0
    frame_id: str = ""
    last_error: str = ""

    def observe(self, message, check_payload):
        self.received += 1
        header = message.header
        stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
        if not header.frame_id or stamp <= 0:
            self.last_error = "missing frame ID or capture stamp"
            return
        if stamp < self.latest_stamp_ns or self.frame_id not in ("", header.frame_id):
            self.last_error = "capture stamp regressed or frame ID changed"
            return
        error = check_payload(message)
        if error:
            self.last_error = error
            return
        if not self.valid:
            self.first_stamp_ns = stamp
            self.frame_id = header.frame_id
        self.latest_stamp_ns = stamp
        self.valid += 1

    @property
    def passed(self):
        return (
            self.valid >= self.minimum
            and self.latest_stamp_ns > self.first_stamp_ns
            and self.received == self.valid
        )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--timeout", type=float, default=35, help="maximum observation time in seconds")
    parser.add_argument("--cloud", action="store_true", help="also require PointCloud2 payloads")
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error("--timeout must be positive and finite")

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import get_rmw_implementation_identifier
    from sensor_msgs.msg import Imu, PointCloud2

    topics = {"/conduit/imu": TopicEvidence("sensor_msgs/msg/Imu", minimum=10)}
    subscriptions = [(Imu, "/conduit/imu", imu_error)]
    if args.cloud:
        topics["/conduit/points"] = TopicEvidence("sensor_msgs/msg/PointCloud2", minimum=3)
        subscriptions.append((PointCloud2, "/conduit/points", cloud_error))

    rclpy.init()
    node = rclpy.create_node("ipad_sensor_receiver_check")
    try:
        def subscribe(message_type, topic, check_payload):
            def callback(message):
                topics[topic].observe(message, check_payload)

            node.create_subscription(message_type, topic, callback, qos_profile_sensor_data)

        for message_type, topic, check_payload in subscriptions:
            subscribe(message_type, topic, check_payload)

        start = time.monotonic()
        while time.monotonic() - start < args.timeout:
            rclpy.spin_once(node, timeout_sec=min(0.2, max(0.0, start + args.timeout - time.monotonic())))
            if all(evidence.passed for evidence in topics.values()):
                break
        passed = all(evidence.passed for evidence in topics.values())
        print(json.dumps(
            {
                "passed": passed,
                "rmw": get_rmw_implementation_identifier(),
                "elapsed_s": round(time.monotonic() - start, 3),
                "topics": {
                    topic: {
                        **asdict(evidence),
                        "publishers_at_end": node.count_publishers(topic),
                        "passed": evidence.passed,
                    }
                    for topic, evidence in topics.items()
                },
            },
            indent=2,
        ))
        return 0 if passed else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
