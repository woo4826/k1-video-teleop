"""Retarget two arm vectors onto the official, fixed-base K1 Rev.2 MuJoCo model."""

import argparse
from collections import deque
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from .arm_frames import ArmGate
from .live_evidence import read_trace, replay_rearms
from .pose_record import read_recording


SIDES = ("left", "right")
ARTICULATIONS = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll")
ARM_NAMES = tuple(f"{side}_{joint}_joint" for side in SIDES for joint in ARTICULATIONS)
COMMAND_RATE_RAD_S = 4.5


def fixed_arm_model(path):
    """Preserve the Rev.2 geometry and inertia, fixing the base and other joints."""
    path = Path(path).resolve()
    root = ET.parse(path).getroot()
    if root.get("model") != "k1_rev2":
        raise ValueError("expected the official k1_rev2 robot MJCF")
    compiler = root.find("compiler")
    compiler.set("meshdir", str((path.parent / compiler.get("meshdir", ".")).resolve()))
    world = root.find("worldbody")
    home = root.find("keyframe/key[@name='home']")
    qpos = home.get("qpos").split()
    base = world.find("body[freejoint]")
    if base is None or len(qpos) < 7 or any(float(value) for value in qpos[7:]):
        raise ValueError("expected the Rev.2 floating base and zero-joint home key")
    base.set("pos", " ".join(qpos[:3]))
    base.set("quat", " ".join(qpos[3:7]))
    base.remove(base.find("freejoint"))
    for body in world.iter("body"):
        for joint in body.findall("joint"):
            name = joint.get("name")
            if name not in ARM_NAMES:
                body.remove(joint)
            else:
                # Engage the simulator limit just before the hard range during
                # contact. The original bounds still govern IK and reporting.
                joint.set("margin", "0.02")
    actuators = root.find("actuator")
    for actuator in list(actuators):
        if actuator.get("joint") not in ARM_NAMES:
            actuators.remove(actuator)
    for section in ("keyframe", "sensor"):
        element = root.find(section)
        if element is not None:
            root.remove(element)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def _unit(vector):
    length = np.linalg.norm(vector)
    if not np.isfinite(length) or length < 0.04:
        raise ValueError("arm segment is too short or non-finite")
    return vector / length


def elbow_opening(shoulder, elbow, wrist):
    upper = _unit(shoulder - elbow)
    forearm = _unit(wrist - elbow)
    return float(np.degrees(np.arccos(np.clip(upper @ forearm, -1, 1))))


class ArmIK:
    def __init__(self, model, neutral, side):
        self.model = model
        names = [f"{side}_{joint}_joint" for joint in ARTICULATIONS]
        ids = [model.joint(name).id for name in names]
        _, shoulder, _, elbow, wrist = ids
        self.shoulder_joint, self.elbow, self.wrist = shoulder, elbow, wrist
        self.qpos_ids = model.jnt_qposadr[ids[:4]]
        self.dof_ids = model.jnt_dofadr[ids[:4]]
        self.limits = model.jnt_range[ids[:4]]
        self.shoulder = neutral.xanchor[shoulder].copy()
        self.upper = np.linalg.norm(neutral.xanchor[elbow] - self.shoulder)
        self.forearm = np.linalg.norm(neutral.xanchor[wrist] - neutral.xanchor[elbow])

    def goals(self, shoulders_elbows_wrists):
        shoulder, elbow, wrist = shoulders_elbows_wrists
        elbow_goal = self.shoulder + self.upper * _unit(elbow - shoulder)
        wrist_goal = elbow_goal + self.forearm * _unit(wrist - elbow)
        return elbow_goal, wrist_goal

    def solve(self, data, elbow_goal, wrist_goal):
        target_dirs = (_unit(elbow_goal - self.shoulder), _unit(wrist_goal - elbow_goal))
        joint_ids = (self.shoulder_joint, self.elbow, self.wrist)
        weights = (0.9, 1.0)

        def residual_and_jacobian(include_jacobian):
            points = data.xanchor[list(joint_ids)]
            vectors = np.diff(points, axis=0)
            lengths = np.linalg.norm(vectors, axis=1)
            directions = vectors / lengths[:, np.newaxis]
            error = ((target_dirs - directions) * np.asarray(weights)[:, np.newaxis]).reshape(6)
            if not include_jacobian:
                return error
            jacobians = []
            for joint, point in zip(joint_ids, points):
                jac = np.zeros((3, self.model.nv))
                mj.mj_jac(self.model, data, jac, None, point, int(self.model.jnt_bodyid[joint]))
                jacobians.append(jac[:, self.dof_ids])
            blocks = []
            for index, direction in enumerate(directions):
                # Differentiate the normalised segment, not the endpoint's distance to the torso.
                tangent = np.eye(3) - np.outer(direction, direction)
                displacement = jacobians[index + 1] - jacobians[index]
                blocks.append(weights[index] * (tangent @ displacement) / lengths[index])
            return error, np.vstack(blocks)

        low, high = self.limits.T
        for _ in range(14):
            error, jac = residual_and_jacobian(True)
            original = data.qpos[self.qpos_ids].copy()
            free = np.ones(4, dtype=bool)
            delta = np.zeros(4)
            # Resolve with blocked joints removed, so their clipped motion does
            # not contaminate the step proposed for the remaining joints.
            while free.any():
                active_jac = jac[:, free]
                lhs = active_jac.T @ active_jac + np.eye(free.sum()) * 0.003**2
                delta[free] = np.linalg.solve(lhs, active_jac.T @ error)
                blocked = free & (((original <= low + 1e-8) & (delta < 0))
                                  | ((original >= high - 1e-8) & (delta > 0)))
                if not blocked.any():
                    break
                free[blocked] = False
                delta[blocked] = 0.0
            delta = np.clip(delta, -0.18, 0.18)
            score = error @ error
            for scale in (1.0, 0.5, 0.25):
                next_q = np.clip(original + scale * delta, low, high)
                data.qpos[self.qpos_ids] = next_q
                mj.mj_forward(self.model, data)
                residual = residual_and_jacobian(False)
                if residual @ residual < score - 1e-10:
                    break
            else:
                data.qpos[self.qpos_ids] = original
                mj.mj_forward(self.model, data)
                return


class UpperBodySim:
    def __init__(self, model_path):
        self.model = fixed_arm_model(model_path)
        self.data = mj.MjData(self.model)
        self.ik = mj.MjData(self.model)
        mj.mj_forward(self.model, self.data)
        self.arms = {side: ArmIK(self.model, self.data, side) for side in SIDES}
        joints = [self.model.joint(name).id for name in ARM_NAMES]
        self.qpos_ids = self.model.jnt_qposadr[joints]
        self.dof_ids = self.model.jnt_dofadr[joints]
        self.actuator_ids = [self.model.actuator(f"{name}_motor").id for name in ARM_NAMES]
        self.bounds = self.model.jnt_range[joints]
        self.target = self.data.qpos.copy()
        self.command = self.target.copy()
        self.goals = {}

    def update_goal(self, positions):
        # Validate each supplied arm before modifying any target.
        goals = {
            side: arm.goals(np.asarray([
                positions[f"{side}_{part}"] for part in ("shoulder", "elbow", "wrist")
            ], dtype=float))
            for side, arm in self.arms.items() if f"{side}_shoulder" in positions
        }
        self.ik.qpos[:] = self.target
        mj.mj_forward(self.model, self.ik)
        for side, targets in goals.items():
            self.arms[side].solve(self.ik, *targets)
        if not np.isfinite(self.ik.qpos).all():
            raise ValueError("non-finite IK result")
        self.target[:] = self.ik.qpos
        self.goals.update(goals)

    def step(self):
        dt = self.model.opt.timestep
        maximum_step = COMMAND_RATE_RAD_S * dt
        self.command += np.clip(self.target - self.command, -maximum_step, maximum_step)
        kp = np.tile([55, 55, 30, 48, 17], 2)
        kd = np.tile([4, 4, 2, 3, 1], 2)
        torque = (kp * (self.command[self.qpos_ids] - self.data.qpos[self.qpos_ids])
                  - kd * self.data.qvel[self.dof_ids] + self.data.qfrc_bias[self.dof_ids])
        low, high = self.model.actuator_ctrlrange[self.actuator_ids].T
        self.data.ctrl[self.actuator_ids] = np.clip(torque, low, high)
        mj.mj_step(self.model, self.data)

    def sample(self):
        mj.mj_kinematics(self.model, self.data)
        joints = self.data.qpos[self.qpos_ids]
        low, high = self.bounds.T
        return {
            "sim_time_s": self.data.time,
            "actuated_joint_rad": dict(zip(ARM_NAMES, joints.tolist())),
            "target_joint_rad": dict(zip(ARM_NAMES, self.target[self.qpos_ids].tolist())),
            "finite": bool(np.isfinite(joints).all()),
            # MuJoCo's joint constraints allow numerical compliance at the boundary.
            "joint_limit_violations": int(np.sum((joints < low - 0.01) | (joints > high + 0.01))),
            "elbow_opening_deg": {
                side: elbow_opening(*self.data.xanchor[[arm.shoulder_joint, arm.elbow, arm.wrist]])
                for side, arm in self.arms.items()
            },
            "wrist_errors_m": {
                side: float(np.linalg.norm(self.data.xanchor[arm.wrist] - self.goals[side][1]))
                for side, arm in self.arms.items() if side in self.goals
            },
            "wrist_actual_m": {
                side: self.data.xanchor[arm.wrist].tolist() for side, arm in self.arms.items()
            },
            "wrist_target_m": {side: goals[1].tolist() for side, goals in self.goals.items()},
        }


def simulate_recording(recording, model_path, publisher=(), *, continuous=False):
    gate = ArmGate(continuous=continuous)
    simulation = UpperBodySim(model_path)
    initial_ns = None
    for frame in read_recording(recording):
        if initial_ns is None:
            initial_ns = frame.received_monotonic_ns
            capture_id = frame.capture_id
            rearms = deque(replay_rearms(publisher, capture_id))
        if publisher and frame.capture_id != capture_id:
            raise ValueError("replay with a publisher trace requires a single capture")
        scheduled_time = (frame.received_monotonic_ns - initial_ns) / 1e9
        while simulation.data.time + simulation.model.opt.timestep <= scheduled_time + 1e-9:
            simulation.step()
        # The live service first drains already received frames before rearming.
        while rearms and rearms[0] < frame.received_monotonic_ns:
            rearms.popleft()
            gate.resume()
        converted = gate.observe(frame, frame.received_monotonic_ns)
        accepted = False
        input_elbows = {}
        if converted:
            try:
                simulation.update_goal({name: joint.position_m for name, joint in converted.items()})
                accepted = True
                input_elbows = {
                    side: elbow_opening(simulation.arms[side].shoulder, *simulation.goals[side])
                    for side in SIDES if f"{side}_shoulder" in converted
                }
            except ValueError:
                gate.armed = False
        yield {
            "sequence": frame.sequence, "accepted": accepted, "armed": gate.armed,
            "source_session": frame.source_session,
            "source_sequence": frame.source_sequence,
            "tracking_state": frame.tracking_state,
            "image_mask": frame.image_mask, "estimated_mask": frame.estimated_mask,
            "input_elbow_opening_deg": input_elbows, **simulation.sample(),
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True, help="official k1_rev2/k1.xml")
    parser.add_argument("--replay", type=Path, required=True, help="recorded ARKit poses")
    parser.add_argument("--continuous", action="store_true", help="replay individual arms with automatic recovery")
    parser.add_argument("--publish-trace", type=Path, help="matching ROS trace with explicit rearm events")
    parser.add_argument("--output", type=Path, required=True, help="new simulation JSONL")
    args = parser.parse_args()
    total = accepted = violations = 0
    if args.continuous and args.publish_trace is not None:
        parser.error("--publish-trace is for manual rearm replay")
    publisher = read_trace(args.publish_trace) if args.publish_trace is not None else ()
    with args.output.open("x", encoding="utf-8") as target:
        for sample in simulate_recording(args.replay, args.model, publisher, continuous=args.continuous):
            target.write(json.dumps(sample, allow_nan=False, separators=(",", ":")) + "\n")
            total += 1
            accepted += sample["accepted"]
            violations += sample["joint_limit_violations"]
    print(json.dumps({"frames": total, "accepted_frames": accepted, "joint_limit_violations": violations}))
    return 0 if accepted and not violations else 1


if __name__ == "__main__":
    raise SystemExit(main())
