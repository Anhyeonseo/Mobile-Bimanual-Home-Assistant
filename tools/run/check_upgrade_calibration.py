#!/usr/bin/env python3
"""Check or regenerate the offline BOM profile, or compare independent observations."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "ros2_ws/src/so101_arm_bridge",
                                     "ros2_ws/src/home_robot_tasks")]


def _unique(pairs):
    out = {}
    for key, value in pairs:
        if key in out:
            raise ValueError(f"duplicate field {key}")
        out[key] = value
    return out


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    group = cli.add_mutually_exclusive_group()
    group.add_argument("--regenerate", action="store_true",
                       help="rebuild only config/robot/elbow_paraflex.calibration.json")
    group.add_argument("--template", action="store_true", help="print an empty measurement document")
    group.add_argument("--observations", type=Path, help="read a measurement document and print residuals")
    args = cli.parse_args()
    from tools.lib.calibration_checks import compare_lengths
    from tools.lib.calibration_observations import evaluate, template
    from tools.lib.upgrade_calibration import PROFILE, build_profile, load_calibration

    if args.regenerate:
        value = json.dumps(build_profile(), indent=2, ensure_ascii=False, allow_nan=False)
        PROFILE.write_text(value+"\n", encoding="utf-8")
    profile = load_calibration()
    if args.template:
        result = template(profile)
    elif args.observations:
        result = evaluate(profile, json.loads(args.observations.read_text(encoding="utf-8"),
                                              object_pairs_hook=_unique))
    else:
        result = dict(calibration_id=profile["calibration_id"], source_id=profile["source_calibration_id"],
                      motion_authorized=False, dimensions=compare_lengths(profile))
    print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ImportError, ValueError, KeyError, TypeError) as exc:
        sys.exit(f"FAIL · {exc}")
