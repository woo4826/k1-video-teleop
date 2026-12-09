from types import SimpleNamespace as Fields
import struct
import unittest

from tools.check_ipad_topics import TopicEvidence, cloud_error, imu_error


def header(nanoseconds, frame_id="sensor_frame"):
    return Fields(stamp=Fields(sec=1, nanosec=nanoseconds), frame_id=frame_id)


class TopicEvidenceTest(unittest.TestCase):
    def test_requires_advancing_capture_clock_and_rejects_regression(self):
        evidence = TopicEvidence("Imu", minimum=2)
        evidence.observe(Fields(header=header(100)), lambda _: None)
        evidence.observe(Fields(header=header(100)), lambda _: None)
        self.assertFalse(evidence.passed)
        evidence.observe(Fields(header=header(200)), lambda _: None)
        self.assertTrue(evidence.passed)
        evidence.observe(Fields(header=header(150)), lambda _: None)
        self.assertFalse(evidence.passed)
        self.assertEqual(evidence.latest_stamp_ns, 1_000_000_200)

    def test_imu_rejects_nonfinite(self):
        imu = Fields(
            linear_acceleration=Fields(x=0.0, y=0.0, z=9.8),
            angular_velocity=Fields(x=0.02, y=0.0, z=0.0),
        )
        self.assertIsNone(imu_error(imu))
        imu.linear_acceleration.z = float("nan")
        self.assertIsNotNone(imu_error(imu))

    def test_cloud_reads_big_endian_points_and_organized_row_padding(self):
        fields = [Fields(name=axis, offset=i * 4, datatype=7, count=1) for i, axis in enumerate("xyz")]
        cloud = Fields(
            width=1, height=2, point_step=12, row_step=16, fields=fields, is_bigendian=True,
            data=bytearray(16) + bytearray(struct.pack(">fff", 1.0, -2.0, 3.0)) + bytearray(4),
        )
        self.assertIsNone(cloud_error(cloud))
        cloud.data.pop()
        self.assertIn("length", cloud_error(cloud))

    def test_all_zero_cloud_is_not_evidence_of_depth(self):
        fields = [Fields(name=axis, offset=i * 4, datatype=7, count=1) for i, axis in enumerate("xyz")]
        cloud = Fields(
            width=1, height=1, point_step=12, row_step=12, fields=fields, is_bigendian=False,
            data=bytearray(12),
        )
        self.assertIn("no finite nonzero XYZ", cloud_error(cloud))
        cloud.data[:] = struct.pack("<fff", 1.0, float("inf"), 3.0)
        self.assertIn("no finite nonzero XYZ", cloud_error(cloud))


if __name__ == "__main__":
    unittest.main()
