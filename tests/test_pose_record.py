import tempfile
from pathlib import Path
from types import SimpleNamespace
import unittest

from k1_teleop.asmagic_capture import from_sdk_frame
from k1_teleop.pose_record import ARM_JOINTS, Joint, PoseFrame, read_recording, summarize


def sdk_frame(people=(), source_timestamp=3.0, tracking_state="tracking"):
    return SimpleNamespace(
        model="arkit", people=people, session_id="native-session",
        sequence=None, source_timestamp=source_timestamp, timestamp=1_796_495_000.0,
        world_frame_id="world-1", tracking_state=tracking_state,
    )


def tracked_person():
    return SimpleNamespace(joints={
        name: SimpleNamespace(world_position=(float(row), 0.0, 1.0),
                              world_rotation=(0.0, 0.0, 0.0, 2.0), tracked=True)
        for row, name in enumerate(ARM_JOINTS)
    })


class PoseRecordTest(unittest.TestCase):
    def record(self, message, sequence=0):
        return from_sdk_frame(
            message, capture_id="session", sequence=sequence, received_monotonic_ns=1000 + sequence,
        )

    def test_world_joint_names_and_capture_clock_round_trip(self):
        original = self.record(sdk_frame((tracked_person(),)))
        decoded = PoseFrame.from_json(original.json_line())
        self.assertEqual(original, decoded)
        self.assertEqual(decoded.joints["right_wrist"].position_m, (5.0, 0.0, 1.0))
        self.assertEqual(decoded.joints["left_shoulder"].orientation_xyzw, (0.0, 0.0, 0.0, 1.0))
        self.assertEqual(decoded.source_monotonic_s, 3.0)
        self.assertTrue(decoded.usable)

    def test_replay_keeps_occlusion_and_missing_body_in_sequence(self):
        occluded = tracked_person()
        occluded.joints["left_wrist"].tracked = False
        frames = [
            self.record(sdk_frame((tracked_person(),)), sequence=0),
            self.record(sdk_frame((occluded,), source_timestamp=3.02), sequence=1),
            self.record(sdk_frame(source_timestamp=3.04, tracking_state="lost"), sequence=2),
        ]
        with tempfile.TemporaryDirectory() as temp:
            capture = Path(temp) / "sample.jsonl"
            capture.write_text("".join(frame.json_line() for frame in frames))
            replay = list(read_recording(capture))
        self.assertEqual(replay, frames)
        self.assertEqual([frame.usable for frame in replay], [True, False, False])
        self.assertEqual(summarize(replay)["source_timestamp_advances"], 2)
        self.assertEqual(summarize(replay)["usable_frames"], 1)

    def test_unknown_tracking_and_missing_world_are_not_usable(self):
        person = tracked_person()
        person.joints["left_elbow"].tracked = None
        person.joints["right_wrist"].world_position = None
        frame = self.record(sdk_frame((person,), source_timestamp=0))
        self.assertIsNone(frame.joints["left_elbow"].tracked)
        self.assertIsNone(frame.source_monotonic_s)
        self.assertFalse(frame.usable)

    def test_interrupted_tracking_is_not_usable_even_if_joints_are_present(self):
        frame = self.record(sdk_frame((tracked_person(),), tracking_state="interrupted"))
        self.assertFalse(frame.usable)

    def test_nonfinite_geometry_cannot_be_serialized(self):
        with self.assertRaises(ValueError):
            Joint((0.0, float("nan"), 1.0), (0.0, 0.0, 0.0, 1.0), True)
        with self.assertRaises(ValueError):
            Joint((0.0, 0.0, 1.0), (0.0, 0.0, 0.0, 0.0), True)
