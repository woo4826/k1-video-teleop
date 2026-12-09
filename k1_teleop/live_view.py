"""Display the latest applied K1 state from the live simulation trace."""

import argparse
import json
from pathlib import Path
import time

import mujoco
from mujoco import viewer

from .k1_sim import ARM_NAMES, fixed_arm_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    args = parser.parse_args()
    model = fixed_arm_model(args.model)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    qpos_addresses = model.jnt_qposadr[[model.joint(name).id for name in ARM_NAMES]]
    with args.trace.open() as source, viewer.launch_passive(
        model, data, show_left_ui=False, show_right_ui=False
    ) as window:
        with window.lock():
            window.cam.lookat[:] = model.stat.center
            window.cam.lookat[2] += model.stat.extent * 0.12
            window.cam.distance = model.stat.extent * 1.35
            window.cam.azimuth = 155
            window.cam.elevation = -8
        window.sync()
        while window.is_running():
            latest = None
            while True:
                line = source.readline()
                if not line.endswith("\n"):
                    if line:
                        source.seek(source.tell() - len(line))
                    break
                row = json.loads(line)
                if row["event"] == "applied":
                    latest = row
            if latest is not None:
                with window.lock():
                    data.time = latest["sim_time_s"]
                    angles = latest["actuated_joint_rad"]
                    data.qpos[qpos_addresses] = [angles[name] for name in ARM_NAMES]
                    mujoco.mj_forward(model, data)
                window.sync()
            time.sleep(1 / 30)


if __name__ == "__main__":
    main()
