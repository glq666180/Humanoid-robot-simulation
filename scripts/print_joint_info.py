import argparse
import math
from pathlib import Path

import mujoco

from tonypi_sim import MODEL_PATH, build_model


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Print TonyPi model joint and actuator information.")
    parser.add_argument("--model", default=str(MODEL_PATH), help="Path to the MJCF model to inspect.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    model, _ = build_model(Path(args.model))

    hinge_joint_names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        for joint_id in range(model.njnt)
        if model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_HINGE
    ]
    actuator_names = [
        mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id)
        for actuator_id in range(model.nu)
    ]

    print(f"model={Path(args.model).name}")
    print(f"hinge_joints={len(hinge_joint_names)}")
    for index, joint_name in enumerate(hinge_joint_names, start=1):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        low, high = model.jnt_range[joint_id]
        print(
            f"  joint[{index:02d}] {joint_name:24s} "
            f"range=({math.degrees(low):7.2f},{math.degrees(high):7.2f}) deg"
        )

    print(f"position_actuators={len(actuator_names)}")
    for index, actuator_name in enumerate(actuator_names, start=1):
        actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_name)
        low, high = model.actuator_ctrlrange[actuator_id]
        joint_id = int(model.actuator_trnid[actuator_id, 0])
        joint_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id)
        print(
            f"  actuator[{index:02d}] {actuator_name:30s} "
            f"joint={joint_name:24s} ctrl=({low:7.2f},{high:7.2f}) configured"
        )


if __name__ == "__main__":
    main()
