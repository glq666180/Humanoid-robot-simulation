import argparse
from pathlib import Path

from play_motion import run_headless
from tonypi_sim import MOTIONS_DIR


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Sanity-check the TonyPi stand motion in headless MuJoCo.")
    parser.add_argument("--motion", default=str(MOTIONS_DIR / "stand.json"), help="Motion JSON used for the stand check.")
    parser.add_argument("--duration", type=float, default=10.0, help="Simulation duration in seconds.")
    parser.add_argument("--max-pitch", type=float, default=10.0, help="Maximum allowed torso pitch in degrees.")
    parser.add_argument("--max-roll", type=float, default=10.0, help="Maximum allowed torso roll in degrees.")
    parser.add_argument("--min-height", type=float, default=0.24, help="Minimum allowed torso height in meters.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    stats = run_headless(Path(args.motion), duration=args.duration, loop=True, scale=None)

    passed = (
        stats["max_pitch_deg"] <= args.max_pitch
        and stats["max_roll_deg"] <= args.max_roll
        and stats["min_torso_height_m"] >= args.min_height
    )

    print(
        f"motion={Path(args.motion).name} duration={stats['duration']:.2f}s "
        f"max_pitch={stats['max_pitch_deg']:.2f}deg/{args.max_pitch:.2f}deg "
        f"max_roll={stats['max_roll_deg']:.2f}deg/{args.max_roll:.2f}deg "
        f"min_height={stats['min_torso_height_m']:.3f}m/{args.min_height:.3f}m "
        f"result={'PASS' if passed else 'FAIL'}"
    )

    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()
