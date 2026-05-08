import argparse
import json
from pathlib import Path

from tonypi_sim import JOINT_ORDER, MOTIONS_DIR, STAND_POSE_DEG, load_joint_mapping, load_motion, sample_motion_deg, stand_pulse_by_joint


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Export MuJoCo joint motions to tentative TonyPi servo values.")
    parser.add_argument("--motion", default=str(MOTIONS_DIR / "stand.json"), help="Path to the motion JSON file.")
    parser.add_argument("--dt", type=float, default=0.04, help="Sampling interval in seconds.")
    parser.add_argument("--servo-range-deg", type=float, default=240.0, help="Assumed full mechanical servo angle range.")
    parser.add_argument("--servo-value-span", type=float, default=1000.0, help="Assumed value span corresponding to the full servo angle range.")
    parser.add_argument("--output", help="Optional path to write exported JSON.")
    return parser.parse_args()


def angle_deg_to_servo_value(angle_deg: float, reference_angle_deg: float, reference_pulse: float, direction: float, units_per_degree: float) -> int:
    return int(round(reference_pulse + direction * (angle_deg - reference_angle_deg) * units_per_degree))


def main() -> None:
    args = parse_args()
    motion = load_motion(Path(args.motion))
    mapping = load_joint_mapping()
    joint_to_servo = mapping["joint_to_servo_id_tentative"]
    joint_direction = mapping["servo_direction_guess"]
    reference_pulse = stand_pulse_by_joint(mapping)
    units_per_degree = args.servo_value_span / args.servo_range_deg

    total_duration = float(motion["frames"][-1]["time"])
    sample_count = max(1, int(round(total_duration / args.dt)))
    samples = []
    for sample_index in range(sample_count + 1):
        t = min(sample_index * args.dt, total_duration)
        pose = sample_motion_deg(motion, t, loop=False)
        samples.append(
            {
                "time": round(t, 4),
                "servos": {
                    str(joint_to_servo[joint_name]): angle_deg_to_servo_value(
                        pose[joint_name],
                        reference_angle_deg=float(STAND_POSE_DEG[joint_name]),
                        reference_pulse=reference_pulse[joint_name],
                        direction=float(joint_direction[joint_name]),
                        units_per_degree=units_per_degree,
                    )
                    for joint_name in JOINT_ORDER
                },
            }
        )

    export = {
        "motion": motion["name"],
        "source_motion_path": motion["path"],
        "servo_value_assumption": {
            "reference_pose": "official stand.d6a + MuJoCo STAND_POSE_DEG",
            "servo_range_deg": args.servo_range_deg,
            "servo_value_span": args.servo_value_span,
            "units_per_degree": units_per_degree,
        },
        "samples": samples,
    }

    payload = json.dumps(export, indent=2, ensure_ascii=False)
    if args.output:
        Path(args.output).write_text(payload, encoding="utf-8")
        print(f"wrote {args.output}")
        return

    print(payload)


if __name__ == "__main__":
    main()
