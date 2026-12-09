"""Calibrate ARKit world coordinates and gate complete upper-body targets."""

from dataclasses import dataclass
import math
from threading import Lock
from uuid import UUID

from .pose_record import ARM_JOINTS, Joint


def _dot(first, second):
    return sum(a * b for a, b in zip(first, second))


def _multiply_xyzw(first, second):
    ax, ay, az, aw = first
    bx, by, bz, bw = second
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


@dataclass(frozen=True)
class Calibration:
    origin: tuple
    axes: tuple
    world_to_base_xyzw: tuple

    @classmethod
    def from_neutral(cls, frame):
        left = frame.joints["left_shoulder"].position_m
        right = frame.joints["right_shoulder"].position_m
        dx, dz = left[0] - right[0], left[2] - right[2]
        width = math.hypot(dx, dz)
        if not 0.1 <= width <= 1.0:
            raise ValueError("neutral shoulder separation is outside 0.1–1.0 m")

        # ARKit +Y is up. The anatomical left vector is measured in the floor plane.
        left_axis = (dx / width, 0.0, dz / width)
        forward_axis = (-left_axis[2], 0.0, left_axis[0])
        axes = (forward_axis, left_axis, (0.0, 1.0, 0.0))
        origin = tuple((a + b) / 2 for a, b in zip(left, right))

        # World→base is +90° about X followed by the calibrated rotation about Z.
        half_yaw = math.atan2(forward_axis[2], forward_axis[0]) / 2
        cy = math.cos(half_yaw) * math.sqrt(0.5)
        sy = math.sin(half_yaw) * math.sqrt(0.5)
        return cls(origin, axes, (cy, sy, sy, cy))

    def apply(self, joint):
        displacement = tuple(a - b for a, b in zip(joint.position_m, self.origin))
        return Joint(
            tuple(_dot(axis, displacement) for axis in self.axes),
            _multiply_xyzw(self.world_to_base_xyzw, joint.orientation_xyzw),
            True,
        )


def observed_sides(frame):
    if frame.person_count != 1 or frame.tracking_state not in ("tracking", "limited"):
        return ()
    return tuple(
        side for side in ("left", "right")
        if all(frame.joints[f"{side}_{part}"].usable for part in ("shoulder", "elbow", "wrist"))
    )


class ArmGate:
    """Latch closed after tracking loss or session change until explicitly rearmed."""

    def __init__(self, timeout_ns=250_000_000, *, continuous=False):
        self.timeout_ns = timeout_ns
        self.continuous = continuous
        self.session = None
        self.native_anchor = None
        self.sequence = -1
        self.source_sequence = None
        self.source_time = None
        self.resume()

    def resume(self):
        self.armed = True
        self.calibration = None
        self.last_valid_ns = None
        self.active_sides = ()

    def expire(self, now_ns):
        if self.last_valid_ns is not None and now_ns - self.last_valid_ns >= self.timeout_ns:
            self.armed = False
            self.active_sides = ()

    def observe(self, frame, now_ns):
        self.expire(now_ns)
        if not 0 <= now_ns - frame.received_monotonic_ns < self.timeout_ns:
            return None
        session = frame_session(frame)
        if self.continuous:
            session = session[:2]
        if session != self.session:
            self.armed = self.continuous or (self.armed and self.last_valid_ns is None)
            self.session = session
            self.native_anchor = None
            self.sequence = -1
            self.source_sequence = self.source_time = None
            self.calibration = self.last_valid_ns = None
            self.active_sides = ()

        if frame.sequence <= self.sequence:
            return None
        self.sequence = frame.sequence
        if self.continuous:
            if frame.person_count > 1:
                self.calibration = None
            sides = observed_sides(frame)
            self.active_sides = ()
            if not sides:
                self.armed = False
                return None
        elif not frame.usable:
            if self.last_valid_ns is not None:
                self.armed = False
            return None
        source_order = (
            (frame.source_sequence, self.source_sequence),
            (frame.source_monotonic_s, self.source_time),
        )
        if any(current is not None and previous is not None and current <= previous
               for current, previous in source_order):
            return None
        if frame.source_sequence is not None:
            self.source_sequence = frame.source_sequence
        if frame.source_monotonic_s is not None:
            self.source_time = frame.source_monotonic_s

        if not self.armed and not self.continuous:
            return None
        if self.continuous:
            anchor = native_anchor_id(frame)
            if anchor is not None:
                if self.native_anchor is not None and anchor != self.native_anchor:
                    self.calibration = None
                    self.armed = False
                self.native_anchor = anchor
        if self.calibration is None:
            if self.continuous and not all(
                frame.joints[f"{side}_shoulder"].usable for side in ("left", "right")
            ):
                return None
            try:
                self.calibration = Calibration.from_neutral(frame)
            except ValueError:
                return None
        self.last_valid_ns = frame.received_monotonic_ns
        if self.continuous:
            self.armed = True
            self.active_sides = sides
            return {
                name: self.calibration.apply(frame.joints[name])
                for name in ARM_JOINTS if name.partition("_")[0] in sides
            }
        return {name: self.calibration.apply(joint) for name, joint in frame.joints.items()}


def native_anchor_id(frame):
    # Native UDP recordings encode the canonical anchor UUID and tracking epoch
    # together. asMagic has its own world-frame IDs and a Unix sender clock.
    if frame.source_unix_s is not None:
        return None
    anchor, _, epoch = frame.world_frame_id.rpartition(":")
    if len(anchor) != 36 or not epoch.isascii() or not epoch.isdecimal():
        return None
    try:
        return anchor if str(UUID(anchor)) == anchor else None
    except ValueError:
        return None


def frame_session(frame):
    return frame.capture_id, frame.source_session, frame.world_frame_id


class LatestInput:
    """Keep the newest pose and the first tracking/session boundary before it."""

    def __init__(self):
        self.lock = Lock()
        self.session = None
        self.latest = None
        self.boundary = None

    def put(self, frame):
        session = frame_session(frame)
        with self.lock:
            changed = self.session is not None and session != self.session
            if self.boundary is None and (changed or not frame.usable):
                self.boundary = frame
            self.latest = frame
            self.session = session

    def take(self):
        with self.lock:
            boundary, latest = self.boundary, self.latest
            self.boundary = self.latest = None
        if boundary is not None and boundary is not latest:
            return boundary, latest
        return (latest,) if latest is not None else ()

    def __bool__(self):
        with self.lock:
            return self.latest is not None
