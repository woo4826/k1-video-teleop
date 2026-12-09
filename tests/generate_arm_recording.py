"""Generate deterministic, clearly synthetic ARKit-space arm movement."""

import argparse
import math
from pathlib import Path

from k1_teleop.pose_record import ARM_JOINTS, Joint, PoseFrame


def feasible_arm_points(model_path):
    import mujoco as mj
    from k1_teleop.k1_sim import fixed_arm_model

    model = fixed_arm_model(model_path)
    data = mj.MjData(model)

    def points(side, sign, amount):
        angles = {"shoulder_pitch": -0.48 * amount, "shoulder_roll": sign * 0.28,
                  "shoulder_yaw": sign * 0.15 * amount, "elbow": 0.65 * amount}
        for part, angle in angles.items():
            data.joint(f"{side}_{part}_joint").qpos[0] = angle
        mj.mj_kinematics(model, data)
        return [data.xanchor[model.joint(f"{side}_{part}_joint").id].copy()
                for part in ("shoulder_roll", "elbow", "wrist_roll")]
    return points


def fixture(model_path=None):
    reachable = feasible_arm_points(model_path) if model_path is not None else None
    dt_ns = 20_000_000
    for sequence in range(450):
        t = sequence * 0.02
        joints = {}
        for side, sign in (("left", 1), ("right", -1)):
            start = 1.0 if side == "left" else 4.0
            amount = max(0.0, min(1.0, (t - start) * 2, (start + 2.4 - t) * 2))
            if 6.7 <= t < 7.6:
                amount = (1 - math.cos(2 * math.pi * (t - 6.7) / 0.9)) / 2
            points = [
                (0.0, sign * 0.2, 0.0),
                (0.12 * amount, sign * 0.23, -0.25 + 0.05 * amount),
                (0.28 * amount, sign * 0.24, -0.49 + 0.23 * amount),
            ] if reachable is None else reachable(side, sign, amount)
            for part, (x, y, z) in zip(("shoulder", "elbow", "wrist"), points):
                joints[f"{side}_{part}"] = Joint((-y, z + 1.5, -x), (0, 0, 0, 1), True)
        present = not (7.6 <= t < 8.0)
        yield PoseFrame(
            "synthetic-arms", sequence, "synthetic-native", sequence, 100.0 + t, None,
            1_000_000_000 + dt_ns * sequence, "synthetic-world",
            "tracking" if present else "lost", int(present),
            joints if present else {name: Joint(None, None, None) for name in ARM_JOINTS},
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--model", type=Path, help="derive reachable fixtures from the official MJCF")
    args = parser.parse_args()
    with args.output.open("x", encoding="utf-8") as output:
        for frame in fixture(args.model):
            output.write(frame.json_line())
