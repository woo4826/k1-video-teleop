import unittest

from k1_teleop.live_evidence import replay_rearms, summarize
from k1_teleop.pose_record import ARM_JOINTS, Joint, PoseFrame


def published(stamp, when):
    return {"event": "published", "stamp_ns": stamp, "input_received_monotonic_ns": when,
            "monotonic_ns": when}


def applied(stamp, when):
    return {"event": "applied", "stamp_ns": stamp, "monotonic_ns": when,
            "finite": True, "joint_limit_violations": 0}


class LiveEvidenceTest(unittest.TestCase):
    def test_fixed_window_counts_missing_input_before_first_publication(self):
        start = 1_000_000_000
        observed = Joint((0.1, 0.2, 0.3), (0, 0, 0, 1), True)
        missing = Joint(None, None, False)
        frames = []
        for seq, arms in enumerate(((), ("right",), ("left", "right"), ())):
            joints = {
                name: observed if name.partition("_")[0] in arms else missing for name in ARM_JOINTS
            }
            frames.append(PoseFrame(
                "measurement", seq, "source", seq, None, None, start + seq * 20_000_000,
                "world", "limited" if arms else "searching", int(bool(arms)), joints,
            ))
        publisher = [
            {**published(1, start + 20_000_000), "capture_id": "measurement"},
            {"event": "capture_end", "monotonic_ns": start + 70_000_000},
        ]
        simulation = [applied(1, start + 25_000_000),
                      {"event": "simulation_end", "monotonic_ns": start + 70_000_000}]
        report = summarize(publisher, simulation, recording=frames, start_sequence=0, steady_seconds=0.06)
        self.assertTrue(report["steady"]["covered"])
        self.assertEqual(report["steady"]["matched"], 1)
        self.assertEqual(report["steady"]["max_apply_gap_ms"], 35)
        self.assertEqual(report["steady"]["input"]["received"], 3)
        self.assertEqual(report["steady"]["input"]["any_arm"], 2)
        self.assertEqual(report["steady"]["input"]["both_arms"], 1)
        report = summarize([], [], recording=frames, start_sequence=0, steady_seconds=0.06)
        self.assertEqual(report["steady"]["applied_hz"], 0)
        self.assertTrue(report["steady"]["input"]["covered"])
        self.assertFalse(report["steady"]["covered"])

    def test_correlates_stamps_and_detects_coverage_and_gate_period(self):
        start = 1_000_000_000
        publisher = [
            published(1, start), published(2, start + 10_000_000),
            {"event": "gate_closed", "reason": "tracking_lost", "monotonic_ns": start + 20_000_000},
            {"event": "rearm", "monotonic_ns": start + 80_000_000},
            published(3, start + 90_000_000),
            {"event": "capture_end", "monotonic_ns": start + 120_000_000},
        ]
        spy = [applied(1, start + 3_000_000), applied(2, start + 23_000_000),
               applied(3, start + 95_000_000), {"event": "simulation_end", "monotonic_ns": start + 130_000_000}]
        report = summarize(publisher, spy, steady_seconds=0.1)
        self.assertEqual(report["matched"], 3)
        self.assertEqual(report["sdk_received_to_applied_p95_ms"], 13)
        self.assertTrue(report["steady"]["covered"])
        self.assertEqual(report["steady"]["applied_hz"], 30)
        self.assertEqual(report["steady"]["max_apply_gap_ms"], 72)
        self.assertEqual(report["gate"]["periods"][0]["latest_apply_after_close_ms"], 3)
        self.assertEqual(report["gate"]["periods"][0]["latest_apply_from_last_valid_sdk_receipt_ms"], 13)
        self.assertEqual(report["gate"]["publications_while_closed"], 0)
        self.assertFalse(summarize(publisher, spy[:-1], steady_seconds=0.1)["steady"]["covered"])

    def test_only_the_matching_capture_can_restore_rearms(self):
        trace = [
            {**published(1, 10), "capture_id": "recording-a"},
            {"event": "rearm", "monotonic_ns": 20},
            {"event": "rearm", "monotonic_ns": 30},
        ]
        self.assertEqual(replay_rearms(trace, "recording-a"), [20, 30])
        self.assertEqual(replay_rearms([], "recording-a"), [])
        with self.assertRaisesRegex(ValueError, "does not belong"):
            replay_rearms(trace, "recording-b")
        with self.assertRaisesRegex(ValueError, "must increase"):
            replay_rearms(trace + trace[1:2], "recording-a")

    def test_duplicate_or_causally_impossible_rows_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "duplicate published"):
            summarize([published(1, 10), published(1, 20)], [])
        with self.assertRaisesRegex(ValueError, "precedes"):
            summarize([published(1, 10)], [applied(1, 9)])
        self.assertEqual(summarize([published(1, 10)], [applied(2, 20)])["unmatched"], 1)
