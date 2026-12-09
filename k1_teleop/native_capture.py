"""Receive Apple ARKit arm poses from the project's iPad app over UDP."""

import argparse
from collections import deque
from contextlib import closing
from ipaddress import IPv4Address
import json
import math
from pathlib import Path
import socket
import time
from uuid import UUID, uuid4

from .pose_record import ARM_JOINTS, Joint, PoseFrame, read_recording, summarize

DEFAULT_PORT = 8210
MAX_PACKET_BYTES = 1200
UINT64_LIMIT = 1 << 64
MISSING = Joint(None, None, False)


def _counter(value):
    if type(value) is not int or not 0 <= value < UINT64_LIMIT:
        raise ValueError("invalid sender counter")
    return value


def _coordinates(value, size):
    if not isinstance(value, list) or len(value) != size or not all(
        type(item) in (int, float) and math.isfinite(item) for item in value
    ):
        raise ValueError("invalid joint coordinates")
    return value


def decode_packet(payload, *, capture_id, sequence, received_monotonic_ns):
    if not 1 <= len(payload) <= MAX_PACKET_BYTES:
        raise ValueError("invalid datagram size")
    packet = json.loads(payload)
    if not isinstance(packet, dict) or type(packet.get("v")) is not int or packet["v"] != 1:
        raise ValueError("unsupported native pose protocol")
    session = str(UUID(packet["session"]))
    anchor = str(UUID(packet["anchor"])) if "anchor" in packet else None
    epoch = _counter(packet["epoch"])
    source_time = packet["t"]
    if type(source_time) not in (float, int) or not math.isfinite(source_time) or source_time <= 0:
        raise ValueError("invalid ARFrame timestamp")
    state = packet["state"]
    raw_joints = packet["joints"]
    if state not in ("searching", "limited", "tracking"):
        raise ValueError("invalid tracking state")
    if not isinstance(raw_joints, list) or len(raw_joints) != len(ARM_JOINTS):
        raise ValueError("expected six joint slots")
    joints = {}
    for name, joint in zip(ARM_JOINTS, raw_joints):
        joints[name] = MISSING if joint is None else Joint(
            _coordinates(joint["p"], 3), _coordinates(joint["q"], 4), True
        )
    has_person = state != "searching"
    person_count = packet.get("people", int(has_person))
    if type(person_count) is not int or person_count < 0 or has_person != (person_count == 1):
        raise ValueError("tracking state contradicts the detected person count")
    if (has_person and anchor is None
            or not has_person and any(joint.usable for joint in joints.values())
            or state == "tracking" and not all(joint.usable for joint in joints.values())):
        raise ValueError("tracking state contradicts the joint or anchor data")

    return PoseFrame(
        capture_id=capture_id,
        sequence=sequence,
        source_session=session,
        source_sequence=_counter(packet["seq"]),
        source_monotonic_s=source_time,
        source_unix_s=None,
        received_monotonic_ns=received_monotonic_ns,
        world_frame_id=f"{anchor or 'none'}:{epoch}",
        tracking_state="multiple_people" if person_count > 1 else state,
        person_count=person_count,
        joints=joints,
        image_mask=packet.get("im"),
        estimated_mask=packet.get("est"),
    )


def frames_from_device(bind, *, port, duration, stop=None, peer=None):
    capture_id = uuid4().hex
    deadline = None if duration is None else time.monotonic() + duration
    sequence = 0
    current = None
    retired = deque(maxlen=32)
    with closing(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) as receiver:
        receiver.bind((bind, port))
        while stop is None or not stop.is_set():
            remaining = 0.1 if deadline is None else deadline - time.monotonic()
            if remaining <= 0:
                return
            receiver.settimeout(min(0.1, remaining))
            try:
                payload, source = receiver.recvfrom(MAX_PACKET_BYTES + 1)
            except (socket.timeout, ConnectionResetError):
                continue
            received_ns = time.monotonic_ns()
            if peer is not None and source[0] != peer:
                continue
            try:
                frame = decode_packet(
                    payload, capture_id=capture_id, sequence=sequence,
                    received_monotonic_ns=received_ns,
                )
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError, RecursionError):
                continue
            if frame.source_session in retired:
                continue
            if current is not None:
                if frame.source_session != current.source_session:
                    retired.append(current.source_session)
                elif (frame.source_sequence <= current.source_sequence
                      or frame.source_monotonic_s <= current.source_monotonic_s):
                    continue
            current = frame
            sequence += 1
            yield frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", type=IPv4Address, default="127.0.0.1", help="listen address (default: loopback)")
    parser.add_argument("--peer", type=IPv4Address, help="accept only this iPad LAN address")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--duration", type=float, default=20)
    parser.add_argument("--output", type=Path, required=True, help="new JSONL under artifacts/")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or not math.isfinite(args.duration) or args.duration <= 0:
        parser.error("expected a valid UDP port and positive finite duration")
    if not args.bind.is_loopback and args.peer is None:
        parser.error("non-loopback capture requires --peer")
    peer = None if args.peer is None else str(args.peer)
    with args.output.open("x", encoding="utf-8") as target:
        for frame in frames_from_device(str(args.bind), port=args.port, duration=args.duration, peer=peer):
            target.write(frame.json_line())
    evidence = summarize(read_recording(args.output))
    print(json.dumps(evidence, indent=2))
    return 0 if evidence["frames"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
