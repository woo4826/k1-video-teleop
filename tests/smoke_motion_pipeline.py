"""Send synthetic arm motion on loopback and verify the recorded K1 pipeline."""

import argparse
import json
import math
from pathlib import Path
import socket
import subprocess
import time
from uuid import uuid4

from generate_arm_recording import fixture
from k1_teleop.native_capture import DEFAULT_PORT, MAX_PACKET_BYTES
from k1_teleop.pose_record import ARM_JOINTS, read_recording


def send(model):
    poses = [row for row in fixture(model) if row.usable][:380]
    neutral = poses[0]
    session = str(uuid4())
    anchor = str(uuid4())
    sequence = 0
    epoch = 0

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sender:
        def transmit(count, pose_for_index):
            nonlocal sequence
            start = time.monotonic()
            for index in range(count):
                time.sleep(max(0.0, start + index / 30 - time.monotonic()))
                pose = pose_for_index(index)
                packet = {
                    "v": 1, "session": session, "seq": sequence, "t": time.monotonic(),
                    "epoch": epoch, "state": "tracking" if pose else "searching",
                    "joints": [
                        {"p": pose.joints[name].position_m, "q": pose.joints[name].orientation_xyzw}
                        if pose else None for name in ARM_JOINTS
                    ],
                }
                if pose:
                    packet["anchor"] = anchor
                datagram = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
                if len(datagram) > MAX_PACKET_BYTES:
                    raise ValueError("synthetic pose exceeds the native packet size")
                sender.sendto(datagram, ("127.0.0.1", DEFAULT_PORT))
                sequence += 1

        def rearm():
            result = subprocess.run(
                ["ros2", "service", "call", "/k1_arkit_pose_adapter/rearm",
                 "std_srvs/srv/Trigger", "{}"],
                timeout=8, capture_output=True, text=True,
            )
            if result.returncode or "success=True" not in result.stdout:
                raise RuntimeError(f"rearm service did not acknowledge: {result.stdout}{result.stderr}")

        transmit(30, lambda _: None)
        epoch += 1
        transmit(1905, lambda index: poses[(index * 5 // 3) % len(poses)])

        # Tracking loss and same-session recovery.
        epoch += 1
        transmit(12, lambda _: None)
        transmit(18, lambda _: neutral)
        rearm()
        transmit(24, lambda _: neutral)

        # A time gap without a change of UUID or epoch.
        time.sleep(0.4)
        transmit(18, lambda _: neutral)
        rearm()
        transmit(24, lambda _: neutral)

        # A new sender session, with packets still arriving.
        session, anchor, sequence, epoch = str(uuid4()), str(uuid4()), 0, 1
        transmit(18, lambda _: neutral)
        rearm()
        transmit(24, lambda _: neutral)
        time.sleep(0.4)


def verify(run):
    live = json.loads((run / "live-summary.json").read_text())
    pose = json.loads((run / "pose-summary.json").read_text())
    replay = json.loads((run / "replay-summary.json").read_text())
    phases = live["gate"]["periods"]
    reasons = [phase["reason"] for phase in phases]
    if (live["steady"]["applied_hz"] < 20
            or not 0 < live["steady"]["sdk_received_to_applied_p95_ms"] <= 150
            or live["unmatched"] or live["joint_limit_violations"] or live["non_finite_updates"]
            or live["gate"]["publications_while_closed"]
            or reasons != ["tracking_lost", "input_timeout", "session_changed", "input_timeout"]
            or any(phase["applied_while_closed"] for phase in phases)
            or any(phase["resumed_ns"] is None for phase in phases[:3])
            or len(live["watchdog_ms"]) != 4 or max(live["watchdog_ms"]) > 250
            or not pose["usable_frames"]
            or pose["source_timestamp_repeats_or_regresses"]
            or replay["frames"] != pose["frames"] or not replay["accepted_frames"]
            or replay["joint_limit_violations"]):
        raise SystemExit("pipeline verification failed, inspect the run summaries")

    with (run / "sim.jsonl").open() as stream:
        applied = [row for row in map(json.loads, stream) if row["event"] == "applied"]
    for phase, next_phase in zip(phases, phases[1:]):
        if not any(phase["resumed_ns"] < row["monotonic_ns"] < next_phase["closed_ns"] for row in applied):
            raise SystemExit("no simulation application after explicit rearm")

    # Compare the first left-only and right-only motions with each preceding neutral interval.
    with (run / "replay.jsonl").open() as stream:
        rows = {row["sequence"]: row for row in map(json.loads, stream) if row["accepted"]}
    frames = list(read_recording(run / "recording.jsonl"))
    replay_times = [frame.received_monotonic_ns for frame in frames if frame.sequence in rows]
    for phase, next_phase in zip(phases, phases[1:]):
        if any(phase["closed_ns"] <= when <= phase["resumed_ns"] for when in replay_times):
            raise SystemExit("replay applied targets before the recorded rearm")
        if not any(phase["resumed_ns"] < when < next_phase["closed_ns"] for when in replay_times):
            raise SystemExit("replay did not restore targets after recorded rearm")
    start = next(frame.source_monotonic_s for frame in frames if frame.usable)
    observed = {}
    for side, rest, stretch in (("left", 0.8, 2.1), ("right", 3.8, 5.1)):
        other = "right" if side == "left" else "left"
        start_row, end_row = [
            rows[min((frame for frame in frames if frame.sequence in rows),
                     key=lambda frame: abs(frame.source_monotonic_s - (start + second))).sequence]
            for second in (rest, stretch)
        ]
        moved, still = [
            math.dist(start_row["wrist_actual_m"][arm], end_row["wrist_actual_m"][arm])
            for arm in (side, other)
        ]
        error = end_row["wrist_errors_m"][side]
        observed[side] = {"wrist_displacement_m": moved, "other_wrist_displacement_m": still,
                          "wrist_target_error_m": error}
        if moved < 0.04 or still > 0.02 or error > 0.05:
            raise SystemExit(f"{side} isolated replay motion did not meet targets: {observed[side]}")
    print(json.dumps({"replay_motion": observed, "result": "passed"}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("send", "verify"))
    parser.add_argument("path", type=Path)
    args = parser.parse_args()
    {"send": send, "verify": verify}[args.action](args.path)


if __name__ == "__main__":
    main()
