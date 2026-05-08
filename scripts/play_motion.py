import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer

from tonypi_sim import (
    JOINT_ORDER,
    MOTIONS_DIR,
    STAND_POSE_DEG,
    blend_pose_with_stand,
    build_model,
    collect_stability_stats,
    initialize_standing_state,
    load_motion,
    motion_duration,
    pose_deg_to_ctrl_rad,
    sample_motion_deg,
)


def resolved_motion_scale(motion: dict, cli_scale: float | None) -> float:
    if cli_scale is not None:
        return cli_scale
    return float(motion.get("mujoco_scale_hint", 1.0))


def apply_motion_frame(model: mujoco.MjModel, data: mujoco.MjData, motion: dict, sim_time: float, loop: bool, scale: float) -> None:
    pose_deg = sample_motion_deg(motion, sim_time, loop=loop)
    pose_deg = blend_pose_with_stand(pose_deg, scale=scale)
    data.ctrl[:] = pose_deg_to_ctrl_rad(model, pose_deg)


def run_viewer(motion_path: Path, loop: bool, hold: bool, print_stats: bool, scale: float | None) -> None:
    model, data = build_model()
    motion = load_motion(motion_path)
    motion_scale = resolved_motion_scale(motion, scale)
    initial_pose = blend_pose_with_stand(motion["frames"][0]["joints"], motion_scale)
    initialize_standing_state(model, data, initial_pose)
    torso_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.perf_counter()
            motion_time = data.time if loop or hold else min(data.time, motion_duration(motion))
            apply_motion_frame(model, data, motion, motion_time, loop=loop, scale=motion_scale)
            mujoco.mj_step(model, data)
            viewer.sync()

            if print_stats and int(data.time * 10) != int((data.time - model.opt.timestep) * 10):
                stats = collect_stability_stats(model, data, torso_body_id)
                print(
                    f"t={data.time:5.2f}s pitch={stats['pitch_deg']:6.2f}deg "
                    f"roll={stats['roll_deg']:6.2f}deg height={stats['torso_height_m']:.3f}m"
                )

            elapsed = time.perf_counter() - step_start
            sleep_time = model.opt.timestep - elapsed
            if sleep_time > 0.0:
                time.sleep(sleep_time)


def run_headless(motion_path: Path, duration: float, loop: bool, scale: float | None) -> dict[str, float]:
    model, data = build_model()
    motion = load_motion(motion_path)
    motion_scale = resolved_motion_scale(motion, scale)
    initial_pose = blend_pose_with_stand(motion["frames"][0]["joints"], motion_scale)
    initialize_standing_state(model, data, initial_pose)
    torso_body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "torso")

    max_pitch = 0.0
    max_roll = 0.0
    min_height = float("inf")
    steps = int(duration / model.opt.timestep)
    for _ in range(steps):
        apply_motion_frame(model, data, motion, data.time, loop=loop, scale=motion_scale)
        mujoco.mj_step(model, data)
        stats = collect_stability_stats(model, data, torso_body_id)
        max_pitch = max(max_pitch, abs(stats["pitch_deg"]))
        max_roll = max(max_roll, abs(stats["roll_deg"]))
        min_height = min(min_height, stats["torso_height_m"])

    return {
        "motion": motion["name"],
        "motion_scale": motion_scale,
        "duration": data.time,
        "max_pitch_deg": max_pitch,
        "max_roll_deg": max_roll,
        "min_torso_height_m": min_height,
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Play a TonyPi motion file on the simplified MuJoCo model.")
    parser.add_argument("--motion", default=str(MOTIONS_DIR / "stand.json"), help="Path to a motion JSON file.")
    parser.add_argument("--headless", action="store_true", help="Run without the viewer and print summary metrics.")
    parser.add_argument("--duration", type=float, default=5.0, help="Headless simulation duration in seconds.")
    parser.add_argument("--loop", action="store_true", help="Loop the motion file.")
    parser.add_argument("--hold", action="store_true", help="Hold the last frame in viewer mode.")
    parser.add_argument("--print-stats", action="store_true", help="Print torso state while the motion is running.")
    parser.add_argument("--scale", type=float, help="Scale motion amplitude around the MuJoCo stand pose.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    motion_path = Path(args.motion)

    if args.headless:
        stats = run_headless(motion_path, args.duration, loop=args.loop, scale=args.scale)
        print(
            f"motion={stats['motion']} scale={stats['motion_scale']:.2f} duration={stats['duration']:.2f}s "
            f"max_pitch={stats['max_pitch_deg']:.2f}deg max_roll={stats['max_roll_deg']:.2f}deg "
            f"min_torso_height={stats['min_torso_height_m']:.3f}m"
        )
        return

    run_viewer(motion_path, loop=args.loop, hold=args.hold, print_stats=args.print_stats, scale=args.scale)


if __name__ == "__main__":
    main()
