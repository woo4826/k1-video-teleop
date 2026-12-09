"""Receive the asMagic ARKit TCP stream and record six world-space joints."""

import argparse
import json
import math
from pathlib import Path
import time
from uuid import uuid4

from .pose_record import ARM_JOINTS, Joint, PoseFrame, read_recording, summarize


def _sender_time(value):
    return float(value) if value is not None and math.isfinite(value) and value > 0 else None


def from_sdk_frame(frame, *, capture_id, sequence, received_monotonic_ns):
    if frame.model != "arkit":
        raise ValueError("recording requires the ARKit body model")
    person, = frame.people or (None,)
    joints = {}
    for name in ARM_JOINTS:
        joint = person.joints.get(name) if person is not None else None
        joints[name] = (
            Joint(joint.world_position, joint.world_rotation, joint.tracked)
            if joint is not None else Joint(None, None, None)
        )
    return PoseFrame(
        capture_id=capture_id,
        sequence=sequence,
        source_session=frame.session_id,
        source_sequence=frame.sequence,
        source_monotonic_s=_sender_time(frame.source_timestamp),
        source_unix_s=_sender_time(frame.timestamp),
        received_monotonic_ns=received_monotonic_ns,
        world_frame_id=frame.world_frame_id,
        tracking_state=frame.tracking_state,
        person_count=len(frame.people),
        joints=joints,
    )


def frames_from_device(host, *, port, duration, stop=None):
    from asmagic import BodyTrackingDataSubscriber

    capture_id = uuid4().hex
    sequence = 0
    subscriber = BodyTrackingDataSubscriber(host, port=port, model="arkit")
    try:
        deadline = None if duration is None else time.monotonic() + duration
        while ((stop is None or not stop.is_set())
               and (deadline is None or time.monotonic() < deadline)):
            timeout_ms = 200 if deadline is None else max(1, min(200, int(
                (deadline - time.monotonic()) * 1000
            )))
            frame = subscriber.receive(timeout=timeout_ms)
            if frame is not None:
                yield from_sdk_frame(
                    frame, capture_id=capture_id, sequence=sequence,
                    received_monotonic_ns=time.monotonic_ns(),
                )
                sequence += 1
    finally:
        subscriber.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="iPad or iPhone LAN address")
    parser.add_argument("--port", type=int, default=8100)
    parser.add_argument("--duration", type=float, default=15, help="capture window in seconds")
    parser.add_argument("--output", type=Path, required=True, help="new JSONL file under artifacts/")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("expected a valid TCP port and positive finite duration")
    with args.output.open("x", encoding="utf-8") as target:
        for frame in frames_from_device(args.host, port=args.port, duration=args.duration):
            target.write(frame.json_line())
    evidence = summarize(read_recording(args.output))
    print(json.dumps(evidence, indent=2))
    return 0 if evidence["frames"] > 0 else 2


if __name__ == "__main__":
    raise SystemExit(main())
