from dataclasses import replace
import unittest

from k1_teleop.arm_frames import ArmGate, Calibration, LatestInput
from k1_teleop.pose_record import ARM_JOINTS, Joint, PoseFrame


def neutral(received_ns=1_000_000_000):
    points = {}
    for side, x in (("left", -0.2), ("right", 0.2)):
        for i, part in enumerate(("shoulder", "elbow", "wrist")):
            points[f"{side}_{part}"] = Joint((x, 1.5 - i * 0.25, 0), (0, 0, 0, 1), True)
    return PoseFrame("capture", 0, "native", None, 10, None, received_ns, "world",
                     "tracking", 1, points)


class ArmFramesTest(unittest.TestCase):
    def test_calibration_is_right_handed_with_anatomical_left_and_up(self):
        frame = neutral()
        basis = Calibration.from_neutral(frame)
        left = basis.apply(frame.joints["left_shoulder"])
        right = basis.apply(frame.joints["right_shoulder"])
        self.assertEqual(left.position_m, (0, 0.2, 0))
        self.assertEqual(right.position_m, (0, -0.2, 0))
        self.assertEqual(basis.apply(frame.joints["left_wrist"]).position_m, (0, 0.2, -0.5))
        front = basis.apply(Joint((0, 1.5, -0.3), (0, 0, 0, 1), True))
        self.assertEqual(front.position_m, (0.3, 0, 0))
        self.assertAlmostEqual(sum(n * n for n in front.orientation_xyzw), 1)

    def test_occlusion_latches_until_an_explicit_rearm(self):
        gate = ArmGate()
        frame = neutral()
        now = frame.received_monotonic_ns
        self.assertEqual(set(gate.observe(frame, now)), set(ARM_JOINTS))
        missing = replace(frame, sequence=1, source_monotonic_s=11, person_count=0)
        self.assertIsNone(gate.observe(missing, now))
        self.assertIsNone(gate.observe(replace(frame, sequence=2, source_monotonic_s=12), now))
        gate.resume()
        self.assertIsNotNone(gate.observe(replace(frame, sequence=3, source_monotonic_s=13), now))

    def test_clock_regression_and_reconnect_do_not_issue_targets(self):
        gate = ArmGate()
        frame = neutral()
        now = frame.received_monotonic_ns
        self.assertIsNotNone(gate.observe(frame, now))
        self.assertIsNone(gate.observe(replace(frame, sequence=1), now))
        self.assertIsNone(gate.observe(replace(frame, source_session="new"), now))
        self.assertFalse(gate.armed)

    def test_delayed_frames_cannot_restart_target_updates(self):
        gate = ArmGate()
        frame = neutral()
        now = frame.received_monotonic_ns
        self.assertIsNotNone(gate.observe(frame, now))
        late = now + 250_000_000
        self.assertIsNone(gate.observe(replace(frame, sequence=1, source_monotonic_s=11), late))
        self.assertIsNone(gate.observe(replace(frame, sequence=2, source_monotonic_s=12,
                                              received_monotonic_ns=late), late))

    def test_continuous_holds_missing_arm_and_recovers_without_rearm(self):
        gate = ArmGate(continuous=True)
        frame = neutral()
        now = frame.received_monotonic_ns
        initial = gate.observe(frame, now)
        partial_joints = dict(frame.joints)
        for name in ARM_JOINTS[:3]:
            partial_joints[name] = Joint(None, None, False)
        partial_joints["right_wrist"] = Joint((0.2, 1, -0.15), (0, 0, 0, 1), True)
        partial = replace(frame, joints=partial_joints, tracking_state="limited",
                          sequence=1, source_monotonic_s=11)
        result = gate.observe(partial, now)
        self.assertEqual(gate.active_sides, ("right",))
        self.assertEqual(set(result), set(ARM_JOINTS[3:]))
        self.assertNotEqual(result["right_wrist"], initial["right_wrist"])
        visible_shoulders = dict(partial_joints, left_shoulder=frame.joints["left_shoulder"])
        startup = ArmGate(continuous=True)
        self.assertEqual(set(startup.observe(replace(partial, joints=visible_shoulders), now)),
                         set(ARM_JOINTS[3:]))

        lost = replace(frame, person_count=0, sequence=2, source_monotonic_s=12)
        self.assertIsNone(gate.observe(lost, now))
        self.assertFalse(gate.armed)
        recovered = replace(frame, sequence=3, source_monotonic_s=13, world_frame_id="a:new-epoch")
        self.assertIsNotNone(gate.observe(recovered, now))
        self.assertEqual(gate.active_sides, ("left", "right"))
        self.assertIsNone(gate.observe(recovered, now))

        late = now + 300_000_000
        gate.expire(late)
        self.assertFalse(gate.armed)
        reconnect = replace(frame, source_session="fresh", received_monotonic_ns=late)
        self.assertIsNotNone(gate.observe(reconnect, late))

    def test_latest_pose_does_not_erase_interrupted_event_with_repeated_clock(self):
        frame = neutral()
        now = frame.received_monotonic_ns
        gate, queue = ArmGate(), LatestInput()
        self.assertIsNotNone(gate.observe(frame, now))
        queue.put(frame)
        queue.take()
        loss = replace(frame, sequence=1, tracking_state="interrupted", person_count=0)
        recovered = replace(frame, sequence=2, source_monotonic_s=11)
        queue.put(loss)
        queue.put(recovered)
        self.assertEqual(queue.take(), (loss, recovered))
        self.assertIsNone(gate.observe(loss, now))
        self.assertIsNone(gate.observe(recovered, now))
        self.assertFalse(gate.armed)
