import argparse
import time

import mujoco
import mujoco.viewer

from tonypi_sim import TonyPiController, build_model, collect_stability_stats


def run_viewer(mode: str, print_stats: bool) -> None:
    model, data = build_model()
    controller = TonyPiController(model, data, mode)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            step_start = time.perf_counter()
            controller.step(data.time)
            mujoco.mj_step(model, data)
            viewer.sync()

            if print_stats and int(data.time * 10) != int((data.time - model.opt.timestep) * 10):
                stats = collect_stability_stats(model, data, controller.torso_body_id)
                print(
                    f"t={data.time:5.2f}s pitch={stats['pitch_deg']:6.2f}deg "
                    f"roll={stats['roll_deg']:6.2f}deg height={stats['torso_height_m']:.3f}m "
                    f"com=({stats['com_x_m']:.3f},{stats['com_y_m']:.3f})"
                )

            elapsed = time.perf_counter() - step_start
            sleep_time = model.opt.timestep - elapsed
            if sleep_time > 0.0:
                time.sleep(sleep_time)


def simulate(mode: str, duration: float) -> dict[str, float]:
    model, data = build_model()
    controller = TonyPiController(model, data, mode)

    max_pitch = 0.0
    max_roll = 0.0
    min_height = float("inf")
    root_x0 = float(data.qpos[0])
    steps = int(duration / model.opt.timestep)
    for _ in range(steps):
        controller.step(data.time)
        mujoco.mj_step(model, data)
        stats = collect_stability_stats(model, data, controller.torso_body_id)
        max_pitch = max(max_pitch, abs(stats["pitch_deg"]))
        max_roll = max(max_roll, abs(stats["roll_deg"]))
        min_height = min(min_height, stats["torso_height_m"])

    return {
        "duration": data.time,
        "max_pitch_deg": max_pitch,
        "max_roll_deg": max_roll,
        "min_torso_height_m": min_height,
        "root_dx_m": float(data.qpos[0] - root_x0),
        "final_com_x_m": float(data.subtree_com[controller.torso_body_id, 0]),
        "final_com_y_m": float(data.subtree_com[controller.torso_body_id, 1]),
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Preview the simplified 18-DOF TonyPi MuJoCo model.")
    parser.add_argument("--mode", choices=("stand", "march", "walk"), default="stand")
    mode_shortcuts = parser.add_mutually_exclusive_group()
    mode_shortcuts.add_argument("--stand", action="store_true", help="Shortcut for --mode stand.")
    mode_shortcuts.add_argument("--march", action="store_true", help="Shortcut for --mode march.")
    mode_shortcuts.add_argument("--walk", action="store_true", help="Shortcut for --mode walk.")
    parser.add_argument("--headless", action="store_true", help="Run without the viewer and print summary metrics.")
    parser.add_argument("--duration", type=float, default=5.0, help="Headless simulation duration in seconds.")
    parser.add_argument("--print-stats", action="store_true", help="Print live torso state in viewer mode.")
    args = parser.parse_args()
    if args.stand:
        args.mode = "stand"
    elif args.march:
        args.mode = "march"
    elif args.walk:
        args.mode = "walk"
    return args


def main() -> None:
    args = parse_args()
    if args.headless:
        stats = simulate(args.mode, args.duration)
        print(
            f"mode={args.mode} duration={stats['duration']:.2f}s "
            f"max_pitch={stats['max_pitch_deg']:.2f}deg max_roll={stats['max_roll_deg']:.2f}deg "
            f"min_torso_height={stats['min_torso_height_m']:.3f}m "
            f"root_dx={stats['root_dx_m']:.3f}m final_com=({stats['final_com_x_m']:.3f},{stats['final_com_y_m']:.3f})"
        )
        return

    run_viewer(args.mode, args.print_stats)


if __name__ == "__main__":
    main()
