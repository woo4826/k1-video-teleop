import unittest

from k1_teleop.pose_batch import BatchCollector
from k1_teleop.pose_record import ARM_JOINTS


class PoseBatchTest(unittest.TestCase):
    def observe(self, collector, name, stamp, now=100, frame="base_link", ros_now=None):
        return collector.observe(name, stamp_ns=stamp, frame_id=frame,
                                 position=(1.0, 2.0, 3.0), now_ns=now,
                                 ros_now_ns=stamp if ros_now is None else ros_now)

    def test_interleaved_stamps_never_make_a_mixed_batch(self):
        collector = BatchCollector()
        for name in ARM_JOINTS[:-1]:
            self.assertIsNone(self.observe(collector, name, 10))
            self.assertIsNone(self.observe(collector, name, 20))
        complete = self.observe(collector, ARM_JOINTS[-1], 20)
        self.assertEqual(complete.stamp_ns, 20)
        self.assertEqual(set(complete.positions), set(ARM_JOINTS))
        self.assertIsNone(self.observe(collector, ARM_JOINTS[-1], 10))

    def test_frame_id_and_time_budget_reject_late_completion(self):
        collector = BatchCollector(max_age_ns=10)
        for name in ARM_JOINTS[:-1]:
            self.observe(collector, name, 10)
        last = ARM_JOINTS[-1]
        self.assertIsNone(self.observe(collector, last, 10, frame="camera_link"))
        self.assertIsNone(self.observe(collector, last, 10, now=110))
        for name in ARM_JOINTS:
            self.assertIsNone(self.observe(collector, name, 10, now=111))

    def test_old_ros_stamp_is_rejected_at_first_delivery(self):
        collector = BatchCollector(max_age_ns=10)
        for name in ARM_JOINTS:
            self.assertIsNone(self.observe(collector, name, 10, ros_now=21))
        self.assertEqual(collector.pending, {})
