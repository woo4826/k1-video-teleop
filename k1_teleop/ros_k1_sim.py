"""Run the fixed-base K1 simulation from synchronized ROS arm pose topics."""

import argparse
import json
import math
from pathlib import Path
import signal
from threading import Event
import time

from .k1_sim import UpperBodySim
from .pose_batch import BatchCollector, PoseBatch
from .pose_record import ARM_JOINTS
from .ros_pose_adapter import topic_for_joint


TIMER_PERIOD_S = 0.005
WATCHDOG_SCHEDULING_MARGIN_NS = 10_000_000


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True, help="official k1_rev2/k1.xml")
    parser.add_argument("--output", type=Path, required=True, help="new simulation JSONL")
    parser.add_argument("--continuous", action="store_true", help="allow complete individual-arm updates")
    parser.add_argument("--duration", type=float, help="optional runtime in seconds")
    args = parser.parse_args()
    if args.duration is not None and (not math.isfinite(args.duration) or args.duration <= 0):
        parser.error("--duration must be positive and finite")

    from geometry_msgs.msg import PoseStamped
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    simulation = UpperBodySim(args.model)
    collector = BatchCollector()
    collectors = {
        side: BatchCollector(joints=[joint for joint in ARM_JOINTS if joint.startswith(side)])
        for side in ("left", "right")
    } if args.continuous else {"both": collector}
    stop = Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, lambda _number, _frame: stop.set())
    signal.signal(signal.SIGTERM, lambda _number, _frame: stop.set())
    node = rclpy.create_node("k1_upper_body_sim")
    started_ns = time.monotonic_ns()
    latest_batches = {}
    last_applied_stamp = 0
    last_input_ns = None
    updates = 0

    def subscribe(name):
        group = name.partition("_")[0] if args.continuous else "both"

        def receive(msg):
            stamp = msg.header.stamp
            pos = msg.pose.position
            batch = collectors[group].observe(
                name, stamp_ns=stamp.sec * 1_000_000_000 + stamp.nanosec,
                frame_id=msg.header.frame_id, position=(pos.x, pos.y, pos.z),
                now_ns=time.monotonic_ns(), ros_now_ns=node.get_clock().now().nanoseconds,
            )
            if batch is not None and batch.stamp_ns > last_applied_stamp:
                latest_batches[group] = batch
        node.create_subscription(
            PoseStamped, topic_for_joint(name), receive,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

    for name in ARM_JOINTS:
        subscribe(name)

    with args.output.open("x", encoding="utf-8", buffering=1) as log:
        def tick():
            nonlocal last_applied_stamp, last_input_ns, updates
            now_ns = time.monotonic_ns()
            batch = None
            if latest_batches:
                stamp = max(item.stamp_ns for item in latest_batches.values())
                matching = [item for item in latest_batches.values() if item.stamp_ns == stamp]
                first = min(item.first_received_ns for item in matching)
                # Give the other arm one extra timer cycle to finish the same ROS stamp.
                if len(matching) == len(collectors) or now_ns - first >= 8_000_000:
                    positions = {name: xyz for item in matching for name, xyz in item.positions.items()}
                    batch = PoseBatch(stamp, first, positions)
                    latest_batches.clear()
                    last_applied_stamp = stamp
            row = None
            if (batch is not None and now_ns - batch.first_received_ns < collector.max_age_ns
                    and collector.fresh_stamp(batch.stamp_ns, node.get_clock().now().nanoseconds)):
                try:
                    simulation.update_goal(batch.positions)
                except ValueError as exc:
                    row = {"event": "rejected", "reason": str(exc), "stamp_ns": batch.stamp_ns}
                else:
                    last_input_ns = batch.first_received_ns
                    updates += 1
                    row = {"event": "applied", "stamp_ns": batch.stamp_ns,
                           "received_monotonic_ns": batch.first_received_ns}
                    if args.continuous:
                        row["active_sides"] = [side for side in ("left", "right")
                                               if f"{side}_shoulder" in batch.positions]
            elif (last_input_ns is not None
                  and now_ns - last_input_ns >= collector.max_age_ns - WATCHDOG_SCHEDULING_MARGIN_NS):
                row = {"event": "input_timeout", "idle_ms": (now_ns - last_input_ns) / 1e6}
                last_input_ns = None

            sim_target = (now_ns - started_ns) / 1e9
            # Keep real-time operation bounded after scheduling delays.
            for _ in range(10):
                if simulation.data.time + simulation.model.opt.timestep > sim_target:
                    break
                simulation.step()
            if row is not None:
                applied_ns = time.monotonic_ns()
                row["monotonic_ns"] = applied_ns
                if row["event"] == "applied":
                    row["receiver_to_sim_ms"] = (applied_ns - batch.first_received_ns) / 1e6
                log.write(json.dumps({**row, **simulation.sample()}, allow_nan=False) + "\n")

        node.create_timer(TIMER_PERIOD_S, tick)
        try:
            end = None if args.duration is None else time.monotonic() + args.duration
            while rclpy.ok() and not stop.is_set() and (end is None or time.monotonic() < end):
                rclpy.spin_once(node, timeout_sec=0.1)
        except KeyboardInterrupt:
            pass
        finally:
            log.write(json.dumps({"event": "simulation_end", "monotonic_ns": time.monotonic_ns()}) + "\n")
            node.destroy_node()
            rclpy.try_shutdown()
    print(json.dumps({"applied_updates": updates}))
    return 0 if updates > 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
