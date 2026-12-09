"""Wrap a synthetic pose recording in the asMagic TCP protocol on loopback."""

import argparse
from itertools import chain, repeat
from pathlib import Path
import time

from asmagic.joints import BODY_JOINT_NAMES
from asmagic.proto.armpose_msg_pb2 import Armpose
import zmq

from k1_teleop.pose_record import read_recording


NATIVE_PARTS = {"shoulder": "arm", "elbow": "forearm", "wrist": "hand"}


def packet(frame, timestamp):
    message = Armpose(
        timestamp=time.time(), source_timestamp=timestamp,
        session_id="synthetic-tcp-" + frame.capture_id,
        tracking_state="tracking" if frame.usable else "searching",
    )
    if not frame.usable:
        return message.SerializeToString()
    message.body_transform.position.x = 0
    message.body_transform.rotation.w = 1
    for name in BODY_JOINT_NAMES:
        message.joints[name].position.x = 0
        message.joints[name].rotation.w = 1
    for name, joint in frame.joints.items():
        side, part = name.split("_")
        native = f"{side}_{NATIVE_PARTS[part]}_joint"
        position, rotation = message.joints[native].position, message.joints[native].rotation
        position.x, position.y, position.z = joint.position_m
        rotation.x, rotation.y, rotation.z, rotation.w = joint.orientation_xyzw
        message.tracked_joints[native] = True
    return message.SerializeToString()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--hold-frames", type=int, default=0, help="repeat last frame at 50 Hz")
    args = parser.parse_args()
    frames = list(read_recording(args.recording))
    if not frames or args.hold_frames < 0:
        parser.error("need a recording and a nonnegative number of hold frames")
    with zmq.Context() as context, context.socket(zmq.PUB) as publisher:
        publisher.bind("tcp://127.0.0.1:8100")
        start = time.monotonic() + 0.5
        for i, frame in enumerate(chain(frames, repeat(frames[-1], args.hold_frames))):
            target = start + i * 0.02
            time.sleep(max(0.0, target - time.monotonic()))
            publisher.send(packet(frame, target))
