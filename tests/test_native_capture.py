import json
import unittest

from k1_teleop.arm_frames import ArmGate
from k1_teleop.native_capture import decode_packet
from k1_teleop.pose_record import ARM_JOINTS, PoseFrame


SESSION = "00000000-0000-0000-0000-000000000001"
ANCHOR = "00000000-0000-0000-0000-000000000002"
SOURCE_JOINTS = [
    {"p": [x, 1.5 - index * 0.25, 0], "q": [0, 0, 0, 1]}
    for x in (-0.2, 0.2) for index in range(3)
]


def packet(**changes):
    fields = dict(v=1, session=SESSION, seq=0, t=100, epoch=1, anchor=ANCHOR,
                  state="tracking", joints=SOURCE_JOINTS)
    fields.update(changes)
    return fields


def decode(data, index=0):
    return decode_packet(json.dumps(data).encode(), capture_id="test", sequence=index,
                         received_monotonic_ns=1_000_000_000 + index * 30_000_000)


class NativeCaptureTest(unittest.TestCase):
    def test_maps_wire_order_and_clocks_to_recording(self):
        frame = decode(packet(seq=9, t=120.125))
        self.assertTrue(frame.usable)
        self.assertEqual(tuple(frame.joints), ARM_JOINTS)
        self.assertEqual(frame.joints["left_wrist"].position_m, (-0.2, 1, 0))
        self.assertEqual(frame.joints["right_elbow"].position_m, (0.2, 1.25, 0))
        self.assertEqual(frame.source_session, SESSION)
        self.assertEqual(frame.world_frame_id, f"{ANCHOR}:1")
        self.assertEqual(frame.source_sequence, 9)
        self.assertEqual(frame.source_monotonic_s, 120.125)
        self.assertIsNone(frame.source_unix_s)

    def test_depth_estimate_preserves_2d_and_3d_provenance(self):
        frame = decode(packet(im=63, est=32))
        self.assertEqual((frame.image_mask, frame.estimated_mask), (63, 32))
        self.assertEqual(PoseFrame.from_json(frame.json_line()), frame)
        with self.assertRaisesRegex(ValueError, "estimated joints require"):
            decode(packet(im=31, est=32))
        missing_wrist = SOURCE_JOINTS[:-1] + [None]
        with self.assertRaisesRegex(ValueError, "estimated joints require"):
            decode(packet(im=63, est=32, state="limited", joints=missing_wrist))

    def test_initial_search_allows_first_calibration(self):
        searching = packet(state="searching", joints=[None] * 6, epoch=0)
        del searching["anchor"]
        empty, tracked = decode(searching), decode(packet(seq=1, t=100.03), 1)
        gate = ArmGate()
        self.assertIsNone(gate.observe(empty, empty.received_monotonic_ns))
        self.assertIsNotNone(gate.observe(tracked, tracked.received_monotonic_ns))

    def test_multiple_people_hold_both_arms_until_single_person_recalibration(self):
        gate = ArmGate(continuous=True)
        first = decode(packet(people=1))
        self.assertIsNotNone(gate.observe(first, first.received_monotonic_ns))
        multiple = decode(packet(seq=1, t=100.03, people=2, state="searching", joints=[None] * 6), 1)
        self.assertEqual((multiple.tracking_state, multiple.person_count), ("multiple_people", 2))
        self.assertEqual(PoseFrame.from_json(multiple.json_line()), multiple)
        self.assertIsNone(gate.observe(multiple, multiple.received_monotonic_ns))
        self.assertEqual(gate.active_sides, ())
        self.assertIsNone(gate.calibration)
        recovered = decode(packet(seq=2, t=100.06, people=1), 2)
        self.assertIsNotNone(gate.observe(recovered, recovered.received_monotonic_ns))
        self.assertEqual(gate.active_sides, ("left", "right"))

    def test_lost_datagram_still_latches_gate_when_epoch_changes(self):
        gate = ArmGate()
        tracked = decode(packet())
        self.assertIsNotNone(gate.observe(tracked, tracked.received_monotonic_ns))
        self.assertIsNone(gate.observe(decode(packet(epoch=2, seq=2, t=100.06), 1),
                                       tracked.received_monotonic_ns + 30_000_000))
        self.assertFalse(gate.armed)

    def test_rejects_contradictory_tracking_and_invalid_coordinates(self):
        for changes in (
            {"v": True},
            {"seq": -1},
            {"t": float("inf")},
            {"joints": [None] * 6},
            {"joints": [{"p": [True, 1, 2], "q": [0, 0, 0, 1]}] * 6},
            {"state": "searching"},
            {"people": 2},
            {"people": True},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                decode(packet(**changes))

    def test_continuous_recalibrates_a_new_anchor_and_waits_for_shoulders(self):
        gate = ArmGate(continuous=True)
        first = decode(packet())
        self.assertIsNotNone(gate.observe(first, first.received_monotonic_ns))

        partial = [None] * 3 + SOURCE_JOINTS[3:]
        same_anchor = decode(packet(seq=1, t=100.03, epoch=2, state="limited", joints=partial), 1)
        self.assertEqual(set(gate.observe(same_anchor, same_anchor.received_monotonic_ns)),
                         set(ARM_JOINTS[3:]))
        rotated = [{"p": [-z, y, x], "q": joint["q"]}
                   for joint in SOURCE_JOINTS for x, y, z in [joint["p"]]]
        replacement = "00000000-0000-0000-0000-000000000003"
        unseen = decode(packet(seq=1, t=100.02, epoch=3, anchor=replacement, joints=rotated), 2)
        self.assertIsNone(gate.observe(unseen, unseen.received_monotonic_ns))
        self.assertIsNotNone(gate.calibration)

        new_partial = decode(packet(seq=2, t=100.06, epoch=3, anchor=replacement,
                                    state="limited", joints=[None] * 3 + rotated[3:]), 3)
        self.assertIsNone(gate.observe(new_partial, new_partial.received_monotonic_ns))
        self.assertFalse(gate.armed)
        self.assertEqual(gate.active_sides, ())
        self.assertIsNone(gate.calibration)

        new_full = decode(packet(seq=3, t=100.09, epoch=3, anchor=replacement, joints=rotated), 4)
        targets = gate.observe(new_full, new_full.received_monotonic_ns)
        self.assertTrue(gate.armed)
        self.assertEqual(targets["right_shoulder"].position_m, (0, -.2, 0))
        self.assertEqual(targets["left_shoulder"].position_m, (0, .2, 0))
