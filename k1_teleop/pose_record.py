"""Versioned JSONL for recording and replaying ARKit arm frames."""

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
from typing import Dict, Optional, Tuple


ARM_JOINTS = tuple(
    f"{side}_{part}"
    for side in ("left", "right")
    for part in ("shoulder", "elbow", "wrist")
)
SCHEMA_VERSION = 1


def _vector(value, length):
    if value is None:
        return None
    if len(value) != length or not all(math.isfinite(n) for n in value):
        raise ValueError(f"expected {length} finite coordinates")
    return tuple(float(n) for n in value)


def _optional_timestamp(value):
    if value is not None and (not math.isfinite(value) or value <= 0):
        raise ValueError("timestamps must be finite positive seconds or null")
    return value


def _sequence(value):
    if type(value) is not int or value < 0:
        raise ValueError("expected a nonnegative integer")
    return value


@dataclass(frozen=True)
class Joint:
    position_m: Optional[Tuple[float, float, float]]
    orientation_xyzw: Optional[Tuple[float, float, float, float]]
    tracked: Optional[bool]

    def __post_init__(self):
        if self.tracked is not None and type(self.tracked) is not bool:
            raise ValueError("tracked must be true, false or null")
        object.__setattr__(self, "position_m", _vector(self.position_m, 3))
        quaternion = _vector(self.orientation_xyzw, 4)
        if quaternion is not None:
            magnitude = math.hypot(*quaternion)
            if magnitude <= 1e-9:
                raise ValueError("zero quaternion")
            quaternion = tuple(n / magnitude for n in quaternion)
        object.__setattr__(self, "orientation_xyzw", quaternion)

    @property
    def usable(self):
        return self.tracked is True and self.position_m is not None and self.orientation_xyzw is not None


@dataclass(frozen=True)
class PoseFrame:
    capture_id: str
    sequence: int
    source_session: str
    source_sequence: Optional[int]
    source_monotonic_s: Optional[float]
    source_unix_s: Optional[float]
    received_monotonic_ns: int
    world_frame_id: str
    tracking_state: str
    person_count: int
    joints: Dict[str, Joint]
    image_mask: Optional[int] = None
    estimated_mask: Optional[int] = None

    def __post_init__(self):
        if not isinstance(self.capture_id, str) or not self.capture_id:
            raise ValueError("capture_id must identify a recording")
        if not all(isinstance(s, str) for s in (self.source_session, self.world_frame_id, self.tracking_state)):
            raise ValueError("sender IDs and tracking state must be strings")
        _sequence(self.sequence)
        _sequence(self.received_monotonic_ns)
        if self.source_sequence is not None:
            _sequence(self.source_sequence)
        _optional_timestamp(self.source_monotonic_s)
        _optional_timestamp(self.source_unix_s)
        if type(self.person_count) is not int or self.person_count < 0:
            raise ValueError("the detected person count must be a nonnegative integer")
        if self.person_count > 1 and any(joint.usable for joint in self.joints.values()):
            raise ValueError("a frame with multiple people cannot contain selected arm poses")
        if set(self.joints) != set(ARM_JOINTS):
            raise ValueError("expected the six named arm joints")
        for mask in (self.image_mask, self.estimated_mask):
            if mask is not None and (type(mask) is not int or not 0 <= mask < 64):
                raise ValueError("invalid joint visibility mask")
        if self.estimated_mask:
            usable_mask = sum(1 << i for i, name in enumerate(ARM_JOINTS) if self.joints[name].usable)
            if self.image_mask is None or self.estimated_mask & ~(usable_mask & self.image_mask):
                raise ValueError("estimated joints require current 2D and usable pose data")

    @property
    def usable(self):
        return (self.tracking_state == "tracking" and self.person_count == 1
                and all(joint.usable for joint in self.joints.values()))

    def json_line(self):
        return json.dumps(
            {"schema_version": SCHEMA_VERSION, **asdict(self)},
            allow_nan=False,
            separators=(",", ":"),
        ) + "\n"

    @classmethod
    def from_json(cls, text):
        data = json.loads(text)
        if not isinstance(data, dict) or data.pop("schema_version", None) != SCHEMA_VERSION:
            raise ValueError("unsupported pose schema")
        data["joints"] = {name: Joint(**joint) for name, joint in data["joints"].items()}
        return cls(**data)


def read_recording(path):
    """Replay in recorded order, preserving tracking-loss frames."""
    with Path(path).open(encoding="utf-8") as source:
        for index, line in enumerate(source, start=1):
            try:
                yield PoseFrame.from_json(line)
            except (ValueError, TypeError, KeyError, AttributeError) as exc:
                raise ValueError(f"{path}:{index}: {exc}") from exc


def summarize(frames):
    counters = Counter(
        frames=0, frames_with_person=0, usable_frames=0,
        source_monotonic_frames=0, source_timestamp_advances=0,
        source_timestamp_repeats_or_regresses=0,
    )
    tracking_states = Counter()
    usable_joints = Counter(dict.fromkeys(ARM_JOINTS, 0))
    clocks = {}
    for frame in frames:
        counters["frames"] += 1
        counters["frames_with_person"] += bool(frame.person_count)
        counters["usable_frames"] += frame.usable
        tracking_states[frame.tracking_state] += 1
        for name, joint in frame.joints.items():
            usable_joints[name] += joint.usable
        if frame.source_monotonic_s is not None:
            counters["source_monotonic_frames"] += 1
            clock = (frame.capture_id, frame.source_session, frame.world_frame_id)
            previous = clocks.get(clock)
            if previous is not None:
                key = ("source_timestamp_advances" if frame.source_monotonic_s > previous
                       else "source_timestamp_repeats_or_regresses")
                counters[key] += 1
            clocks[clock] = frame.source_monotonic_s
    return {**counters, "tracking_states": dict(tracking_states), "usable_joints": dict(usable_joints)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(read_recording(args.recording)), indent=2))


if __name__ == "__main__":
    main()
