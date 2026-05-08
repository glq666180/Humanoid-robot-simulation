import argparse
import ast
import json
import sqlite3
from pathlib import Path

from tonypi_sim import JOINT_ORDER, MOTIONS_DIR, STAND_POSE_DEG, load_joint_mapping, stand_pulse_by_joint


ROOT = Path(__file__).resolve().parents[1]
OFFICIAL_ACTION_DIR = ROOT / "TonyPi" / "ActionGroups"
ACTION_GROUP_DICT_PATH = ROOT / "TonyPi" / "ActionGroupDict.py"
MUJOCO_SCALE_HINTS = {
    "go_forward": 0.4,
    "back_fast": 0.4,
    "left_move_fast": 0.45,
    "right_move_fast": 0.45,
}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Convert an official TonyPi .d6a ActionGroup into a MuJoCo motion JSON.")
    parser.add_argument("--action", help="Official action name or path to a .d6a file.")
    parser.add_argument(
        "--batch",
        choices=("common", "all"),
        help="Import a predefined batch of official actions into motions/official_*.json.",
    )
    parser.add_argument("--servo-range-deg", type=float, default=240.0, help="Assumed full mechanical servo angle range.")
    parser.add_argument("--servo-value-span", type=float, default=1000.0, help="Assumed pulse span corresponding to the full servo angle range.")
    parser.add_argument("--output", help="Optional output path. Defaults to motions/<action>.json")
    return parser.parse_args()


def resolve_action_path(action: str) -> Path:
    path = Path(action)
    if path.suffix.lower() != ".d6a":
        path = OFFICIAL_ACTION_DIR / f"{action}.d6a"
    elif not path.is_absolute():
        path = ROOT / path
    return path


def load_action_rows(action_path: Path) -> list[tuple]:
    conn = sqlite3.connect(action_path)
    cur = conn.cursor()
    cur.execute("select * from ActionGroup order by [Index] asc")
    rows = cur.fetchall()
    conn.close()
    if not rows:
        raise ValueError(f"No ActionGroup rows found in {action_path}")
    return rows


def load_common_action_names() -> list[str]:
    module = ast.parse(ACTION_GROUP_DICT_PATH.read_text(encoding="utf-8"))
    for node in module.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "action_group_dict":
                    mapping = ast.literal_eval(node.value)
                    names = []
                    for value in mapping.values():
                        if value not in names:
                            names.append(value)
                    return names
    raise ValueError(f"Could not parse action_group_dict from {ACTION_GROUP_DICT_PATH}")


def pulse_to_angle_deg(pulse: float, reference_pulse: float, reference_angle_deg: float, direction: float, units_per_degree: float) -> float:
    return reference_angle_deg + direction * (pulse - reference_pulse) / units_per_degree


def convert_action(action_path: Path, servo_range_deg: float, servo_value_span: float, output_path: Path) -> Path:
    rows = load_action_rows(action_path)
    mapping = load_joint_mapping()
    joint_to_servo = mapping["joint_to_servo_id_tentative"]
    joint_direction = mapping["servo_direction_guess"]
    reference_pulse = stand_pulse_by_joint(mapping)
    units_per_degree = servo_value_span / servo_range_deg

    frames = []
    elapsed_time_s = 0.0
    for row in rows:
        duration_ms = float(row[1])
        servo_values = {servo_id: float(row[servo_id + 1]) for servo_id in range(1, 19)}
        joints = {}
        for joint_name in JOINT_ORDER:
            servo_id = int(joint_to_servo[joint_name])
            joints[joint_name] = round(
                pulse_to_angle_deg(
                    pulse=servo_values[servo_id],
                    reference_pulse=reference_pulse[joint_name],
                    reference_angle_deg=float(STAND_POSE_DEG[joint_name]),
                    direction=float(joint_direction[joint_name]),
                    units_per_degree=units_per_degree,
                ),
                3,
            )
        frames.append({"time": round(elapsed_time_s, 4), "joints": joints})
        elapsed_time_s += duration_ms / 1000.0

    payload = {
        "name": action_path.stem,
        "robot": "Hiwonder TonyPi",
        "units": "degree",
        "description": f"Imported from official TonyPi ActionGroup {action_path.name}",
        "source_action_group": str(action_path),
        "mujoco_scale_hint": MUJOCO_SCALE_HINTS.get(action_path.stem, 1.0),
        "conversion_assumption": {
            "reference_pose": "official stand.d6a + MuJoCo STAND_POSE_DEG",
            "servo_range_deg": servo_range_deg,
            "servo_value_span": servo_value_span,
            "units_per_degree": units_per_degree,
        },
        "joint_order": JOINT_ORDER,
        "frames": frames,
    }

    if not output_path.is_absolute():
        output_path = ROOT / output_path
    output_path.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
    return output_path


def main() -> None:
    args = parse_args()

    if not args.action and not args.batch:
        raise SystemExit("Specify --action <name> or --batch <common|all>.")
    if args.action and args.batch:
        raise SystemExit("Use either --action or --batch, not both.")

    if args.action:
        action_path = resolve_action_path(args.action)
        output_path = Path(args.output) if args.output else (MOTIONS_DIR / f"{action_path.stem}.json")
        written = convert_action(action_path, args.servo_range_deg, args.servo_value_span, output_path)
        print(f"wrote {written}")
        return

    if args.output:
        raise SystemExit("--output is only supported with --action.")

    if args.batch == "common":
        action_names = load_common_action_names()
    else:
        action_names = sorted(path.stem for path in OFFICIAL_ACTION_DIR.glob("*.d6a"))

    written_files = []
    for action_name in action_names:
        action_path = resolve_action_path(action_name)
        if not action_path.exists():
            continue
        output_path = MOTIONS_DIR / f"official_{action_path.stem}.json"
        written_files.append(convert_action(action_path, args.servo_range_deg, args.servo_value_span, output_path))

    for path in written_files:
        print(f"wrote {path}")
    print(f"imported={len(written_files)}")


if __name__ == "__main__":
    main()
