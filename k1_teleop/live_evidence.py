"""Join adapter and MuJoCo traces and report same-host motion evidence."""

import argparse
from collections import Counter
from itertools import chain
import json
import math
from pathlib import Path

from .arm_frames import observed_sides
from .pose_record import read_recording


def read_trace(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def replay_rearms(publisher, capture_id):
    """Return the explicit rearm times from the publisher of this recording."""
    capture_ids = {row["capture_id"] for row in publisher if row.get("event") == "published"}
    times = [row["monotonic_ns"] for row in publisher if row.get("event") == "rearm"]
    if (capture_ids or times) and capture_ids != {capture_id}:
        raise ValueError("publisher trace does not belong to this capture")
    if (any(type(value) is not int or value < 0 for value in times)
            or any(previous >= current for previous, current in zip(times, times[1:]))):
        raise ValueError("publisher rearm times must increase")
    return times


def _p95(values):
    return sorted(values)[math.ceil(len(values) * 0.95) - 1] if values else None


def _pause_evidence(publisher, applied):
    closed_ns = None
    last_received_ns = None
    periods = []
    violations = 0
    for row in publisher:
        event = row.get("event", "published")
        if event == "gate_closed" and closed_ns is None:
            closed_ns = row["monotonic_ns"]
            periods.append({"closed_ns": closed_ns, "reason": row["reason"], "resumed_ns": None,
                            "last_valid_sdk_receipt_ns": last_received_ns})
        elif event in ("rearm", "tracking_restored") and closed_ns is not None:
            periods[-1]["resumed_ns"] = row["monotonic_ns"]
            closed_ns = None
            last_received_ns = None
        elif event == "published":
            if closed_ns is None:
                last_received_ns = row["input_received_monotonic_ns"]
            else:
                violations += 1

    for period in periods:
        close = period["closed_ns"]
        resume = period["resumed_ns"]
        elapsed = [(row["monotonic_ns"] - close) / 1e6 for row in applied
                   if row["monotonic_ns"] >= close and (resume is None or row["monotonic_ns"] < resume)]
        period["applied_while_closed"] = len(elapsed)
        period["latest_apply_after_close_ms"] = max(elapsed, default=None)
        last_received = period["last_valid_sdk_receipt_ns"]
        settling = [(row["monotonic_ns"] - last_received) / 1e6 for row in applied
                    if last_received is not None and row["monotonic_ns"] >= last_received
                    and (resume is None or row["monotonic_ns"] < resume)]
        period["latest_apply_from_last_valid_sdk_receipt_ms"] = max(settling, default=None)
    return {"periods": periods, "publications_while_closed": violations}


def _recording_window(frames, start_sequence, seconds):
    frames = iter(frames)
    first = next((frame for frame in frames if frame.sequence == start_sequence), None)
    if first is None:
        raise ValueError("start sequence was not found in the recording")
    start = first.received_monotonic_ns
    end = start + int(seconds * 1e9)
    counts = Counter()
    sessions = set()
    covered = False
    for frame in chain((first,), frames):
        if frame.capture_id != first.capture_id:
            raise ValueError("measurement window must use one recording")
        if frame.received_monotonic_ns >= end:
            covered = True
            break
        sessions.add(frame.source_session)
        counts[len(observed_sides(frame))] += 1
    received = sum(counts.values())
    any_arm = counts[1] + counts[2]
    return start, first.capture_id, {
        "covered": covered,
        "start_sequence": first.sequence,
        "sender_sessions": len(sessions),
        "received": received,
        "received_hz": received / seconds,
        "any_arm": any_arm,
        "any_arm_fraction": any_arm / received,
        "both_arms": counts[2],
        "both_arms_fraction": counts[2] / received,
    }


def summarize(publisher, simulation, *, offset_s=0.0, steady_seconds=None,
              recording=None, start_sequence=None):
    by_stamp = {}
    for row in publisher:
        if row.get("event", "published") == "published":
            stamp = row["stamp_ns"]
            if stamp in by_stamp:
                raise ValueError("duplicate published ROS stamp")
            by_stamp[stamp] = row

    applied = [row for row in simulation if row["event"] == "applied"]
    unmatched = 0
    matched = []
    applied_stamps = set()
    for row in applied:
        stamp = row["stamp_ns"]
        if stamp in applied_stamps:
            raise ValueError("duplicate applied ROS stamp")
        applied_stamps.add(stamp)
        publication = by_stamp.get(stamp)
        if publication is None:
            unmatched += 1
            continue
        elapsed = row["monotonic_ns"] - publication["input_received_monotonic_ns"]
        if elapsed < 0:
            raise ValueError("applied time precedes receipt in the publication trace")
        matched.append((row["monotonic_ns"], elapsed / 1e6))

    steady = None
    observed = None
    start = None
    if recording is not None:
        start, capture_id, observed = _recording_window(recording, start_sequence, steady_seconds)
        if any(row["capture_id"] != capture_id for row in by_stamp.values()):
            raise ValueError("publisher trace does not belong to this recording")
    elif steady_seconds is not None and by_stamp:
        start = min(row["input_received_monotonic_ns"] for row in by_stamp.values()) + int(offset_s * 1e9)
    if start is not None:
        end = start + int(steady_seconds * 1e9)
        publisher_covered = any(row.get("monotonic_ns", row.get("published_monotonic_ns", 0)) >= end
                                for row in publisher)
        simulation_covered = any(row["monotonic_ns"] >= end for row in simulation)
        window = [(now, latency) for now, latency in matched if start <= now < end]
        boundaries = [start] + sorted(now for now, _ in window) + [end]
        steady = {
            "covered": publisher_covered and simulation_covered,
            "seconds": steady_seconds,
            "matched": len(window),
            "applied_hz": len(window) / steady_seconds,
            "sdk_received_to_applied_p95_ms": _p95([latency for _, latency in window]),
            "max_apply_gap_ms": max(b - a for a, b in zip(boundaries, boundaries[1:])) / 1e6,
        }
        if observed is not None:
            steady["covered"] = steady["covered"] and observed["covered"]
            steady["input"] = observed

    return {
        "published": len(by_stamp),
        "applied": len(applied),
        "matched": len(matched),
        "unmatched": unmatched,
        "sdk_received_to_applied_p95_ms": _p95([elapsed for _, elapsed in matched]),
        "watchdog_ms": [row["idle_ms"] for row in simulation if row["event"] == "input_timeout"],
        "joint_limit_violations": sum(row["joint_limit_violations"] for row in applied),
        "non_finite_updates": sum(not row["finite"] for row in applied),
        "steady": steady,
        "gate": _pause_evidence(publisher, applied),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("publisher", type=Path)
    parser.add_argument("simulation", type=Path)
    parser.add_argument("--offset", type=float, default=0.0, help="seconds after first SDK receipt")
    parser.add_argument("--steady-seconds", type=float, help="steady window length")
    parser.add_argument("--recording", type=Path, help="pose recording for a fixed measurement window")
    parser.add_argument("--start-sequence", type=int, help="first recorded frame in the measurement window")
    args = parser.parse_args()
    if not math.isfinite(args.offset) or args.offset < 0:
        parser.error("--offset must be finite and nonnegative")
    if args.steady_seconds is not None and (not math.isfinite(args.steady_seconds)
                                            or args.steady_seconds <= 0):
        parser.error("--steady-seconds must be finite and positive")
    if args.offset and args.steady_seconds is None:
        parser.error("--offset requires --steady-seconds")
    if (args.recording is None) != (args.start_sequence is None):
        parser.error("--recording and --start-sequence must be supplied together")
    if args.recording is not None and (
        args.steady_seconds is None or args.offset or args.start_sequence < 0
    ):
        parser.error("a fixed window requires --steady-seconds, a nonnegative sequence and no offset")
    try:
        result = summarize(read_trace(args.publisher), read_trace(args.simulation),
                           offset_s=args.offset, steady_seconds=args.steady_seconds,
                           recording=read_recording(args.recording) if args.recording else None,
                           start_sequence=args.start_sequence)
    except (OSError, KeyError, ValueError) as exc:
        parser.exit(2, f"{exc}\n")
    print(json.dumps(result, indent=2, allow_nan=False))
    covered = args.steady_seconds is None or bool(result["steady"] and result["steady"]["covered"])
    return 0 if result["matched"] and not result["unmatched"] and covered else 1


if __name__ == "__main__":
    raise SystemExit(main())
