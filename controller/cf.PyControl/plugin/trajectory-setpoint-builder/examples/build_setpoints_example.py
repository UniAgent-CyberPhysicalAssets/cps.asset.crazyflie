#!/usr/bin/env python3
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from trajectory_setpoint_builder import TrajectorySetpointBuilder  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("space_yaml", help="Path to a space YAML file")
    parser.add_argument("trajectories", nargs="*", help="Names such as square triangle scan")
    parser.add_argument("--random-seed", type=int, default=None)
    parser.add_argument("--json", action="store_true", help="Print setpoints as JSON")
    args = parser.parse_args()

    setpoints = TrajectorySetpointBuilder.build_from_yaml(
        args.space_yaml, args.trajectories, random_seed=args.random_seed
    )
    if args.json:
        print(json.dumps(setpoints, indent=2))
    elif setpoints is None:
        print("No trajectory selected (setpoints=None).")
    else:
        print(f"Generated {len(setpoints)} setpoints")
        for i, point in enumerate(setpoints):
            print(f"{i:03d}: x={point[0]: .3f}, y={point[1]: .3f}, z={point[2]: .3f}, yaw={point[3]: .1f} deg")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
