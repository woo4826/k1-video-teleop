"""Publish synchronized K1 arm poses from live ARKit or a recording."""

import argparse
from contextlib import nullcontext
from dataclasses import replace
from ipaddress import IPv4Address
import json
from pathlib import Path
import signal
from threading import Event, Thread
import time

from .arm_frames import ArmGate, LatestInput
from .native_capture import DEFAULT_PORT, frames_from_device
from .pose_record import ARM_JOINTS, read_recording


def topic_for_joint(name):
    side, part = name.split("_")
    return f"/k1_mocap/{side[0]}_{part}_pose"


def replay_frames(path, stop):
    first_source_ns = None
    start = time.monotonic_ns()
    for frame in read_recording(path):
        if first_source_ns is None:
            first_source_ns = frame.received_monotonic_ns
        target_ns = start + frame.received_monotonic_ns - first_source_ns
        if stop.wait(max(0, target_ns - time.monotonic_ns()) / 1e9):
            return
        yield replace(frame, received_monotonic_ns=time.monotonic_ns())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--native", action="store_true", help="listen for the project's iPad ARKit app")
    source.add_argument("--live", help="legacy asMagic TCP sender address")
    source.add_argument("--replay", type=Path, help="ARKit JSONL recording")
    parser.add_argument("--port", type=int, help="UDP listen port, or TCP port for --live")
    parser.add_argument("--bind", type=IPv4Address, default="127.0.0.1", help="native listen address (default: loopback)")
    parser.add_argument("--peer", type=IPv4Address, help="native iPad sender LAN address")
    parser.add_argument("--record-output", type=Path, help="new JSONL for all live input frames")
    parser.add_argument("--continuous", action="store_true", help="resume visible arms automatically in simulation")
    parser.add_argument("--trace-output", type=Path, help="new JSONL for ROS stamps and tracking transitions")
    args = parser.parse_args()
    port = args.port if args.port is not None else (8100 if args.live else DEFAULT_PORT)
    if not 1 <= port <= 65535:
        parser.error("expected a valid port")
    if args.native and not args.bind.is_loopback and args.peer is None:
        parser.error("non-loopback capture requires --peer")
    if args.replay and args.record_output:
        parser.error("--record-output requires live input")

    from geometry_msgs.msg import PoseStamped
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from std_srvs.srv import Trigger

    stop, done = Event(), Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda _number, _frame: stop.set())
    signal.signal(signal.SIGTERM, lambda _number, _frame: stop.set())
    node = rclpy.create_node("k1_arkit_pose_adapter")
    gate = ArmGate(continuous=args.continuous)
    pending = LatestInput()
    errors = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    publishers = {
        name: node.create_publisher(PoseStamped, topic_for_joint(name), qos)
        for name in ARM_JOINTS
    }

    def write_trace(event, **fields):
        if trace is not None:
            row = {"event": event, "monotonic_ns": time.monotonic_ns(), **fields}
            trace.write(json.dumps(row, allow_nan=False) + "\n")

    def check_timeout(now_ns):
        was_armed = gate.armed
        gate.expire(now_ns)
        if was_armed and not gate.armed:
            write_trace("gate_closed", reason="input_timeout")

    def observe(frame, now_ns):
        was_armed, session, anchor = gate.armed, gate.session, gate.native_anchor
        targets = gate.observe(frame, now_ns)
        if args.continuous and session != gate.session and session is not None:
            write_trace("sender_session_changed", sequence=frame.sequence)
        if not was_armed and gate.armed and targets is not None:
            write_trace("tracking_restored", sequence=frame.sequence)
        if was_armed and not gate.armed and (not args.continuous or gate.last_valid_ns is not None):
            reason = "tracking_lost"
            if frame.person_count > 1:
                reason = "multiple_people"
            elif anchor is not None and session == gate.session and anchor != gate.native_anchor:
                reason = "anchor_changed"
            elif frame.usable and session != gate.session:
                reason = "session_changed"
            write_trace(
                "gate_closed",
                reason=reason,
                capture_id=frame.capture_id,
                sequence=frame.sequence,
                input_received_monotonic_ns=frame.received_monotonic_ns,
            )
        return targets

    def receive():
        try:
            if args.native:
                peer = None if args.peer is None else str(args.peer)
                frames = frames_from_device(str(args.bind), port=port, duration=None, stop=stop, peer=peer)
            elif args.live:
                from .asmagic_capture import frames_from_device as asmagic_frames

                frames = asmagic_frames(args.live, port=port, duration=None, stop=stop)
            else:
                frames = replay_frames(args.replay, stop)
            recording_file = (args.record_output.open("x", encoding="utf-8", buffering=1)
                              if args.record_output else nullcontext())
            with recording_file as recording:
                for frame in frames:
                    if recording is not None:
                        recording.write(frame.json_line())
                    pending.put(frame)
        except Exception as exc:
            errors.append(exc)
        finally:
            done.set()

    def resume(_request, response):
        frames = pending.take()
        now_ns = time.monotonic_ns()
        check_timeout(now_ns)
        for frame in frames:
            observe(frame, now_ns)
        gate.resume()
        write_trace("rearm")
        response.success = True
        response.message = "Waiting for a fresh neutral frame."
        return response

    def publish():
        frames = pending.take()
        now_ns = time.monotonic_ns()
        check_timeout(now_ns)
        converted = None
        for frame in frames:
            converted = observe(frame, now_ns)
        if converted is None:
            return
        stamp = node.get_clock().now().to_msg()
        for name, joint in converted.items():
            pose = PoseStamped()
            pose.header.stamp = stamp
            pose.header.frame_id = "base_link"
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = joint.position_m
            (pose.pose.orientation.x, pose.pose.orientation.y,
             pose.pose.orientation.z, pose.pose.orientation.w) = joint.orientation_xyzw
            publishers[name].publish(pose)
        published_ns = time.monotonic_ns()
        write_trace(
            "published",
            **({"active_sides": gate.active_sides} if args.continuous else {}),
            capture_id=frame.capture_id,
            sequence=frame.sequence,
            source_monotonic_s=frame.source_monotonic_s,
            input_received_monotonic_ns=frame.received_monotonic_ns,
            published_monotonic_ns=published_ns,
            stamp_ns=stamp.sec * 1_000_000_000 + stamp.nanosec,
        )

    node.create_service(Trigger, "~/rearm", resume)
    node.create_timer(0.005, publish)
    reader = Thread(target=receive, daemon=True)
    try:
        trace_file = (args.trace_output.open("x", encoding="utf-8", buffering=1)
                      if args.trace_output else nullcontext())
        with trace_file as trace:
            reader.start()
            try:
                while rclpy.ok() and not stop.is_set() and (not done.is_set() or pending):
                    rclpy.spin_once(node, timeout_sec=0.1)
            finally:
                write_trace("capture_end")
            if errors:
                raise errors[0]
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        if reader.ident is not None:
            reader.join(timeout=0.5)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
