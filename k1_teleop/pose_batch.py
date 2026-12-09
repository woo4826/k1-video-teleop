"""Assemble arm messages with an identical ROS stamp in bounded time."""

from dataclasses import dataclass
import math

from .pose_record import ARM_JOINTS


@dataclass
class PoseBatch:
    stamp_ns: int
    first_received_ns: int
    positions: dict


class BatchCollector:
    def __init__(self, max_age_ns=250_000_000, keep=8, *, joints=ARM_JOINTS):
        self.max_age_ns = max_age_ns
        self.keep = keep
        self.joints = tuple(joints)
        self.latest_stamp = 0
        self.pending = {}

    def fresh_stamp(self, stamp_ns, ros_now_ns):
        return 0 <= ros_now_ns - stamp_ns < self.max_age_ns

    def observe(self, name, *, stamp_ns, frame_id, position, now_ns, ros_now_ns):
        if (stamp_ns <= self.latest_stamp or frame_id != "base_link"
                or not self.fresh_stamp(stamp_ns, ros_now_ns)
                or name not in self.joints or len(position) != 3 or not all(map(math.isfinite, position))):
            return None
        expired = (stamp for stamp, batch in self.pending.items()
                   if now_ns - batch.first_received_ns >= self.max_age_ns)
        self.latest_stamp = max(expired, default=self.latest_stamp)
        self.pending = {
            stamp: batch for stamp, batch in self.pending.items()
            if stamp > self.latest_stamp
        }
        if stamp_ns <= self.latest_stamp:
            return None
        batch = self.pending.setdefault(stamp_ns, PoseBatch(stamp_ns, now_ns, {}))
        batch.positions.setdefault(name, tuple(position))
        if len(batch.positions) == len(self.joints):
            self.latest_stamp = stamp_ns
            self.pending = {stamp: item for stamp, item in self.pending.items() if stamp > stamp_ns}
            return batch
        if len(self.pending) > self.keep:
            self.latest_stamp = min(self.pending)
            del self.pending[self.latest_stamp]
        return None
