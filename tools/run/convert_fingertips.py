#!/usr/bin/env python3
"""Inspect or rebuild the offline ParaFlex inner-tip calibration. No device I/O."""
import argparse
import json
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/p) for p in (".", "build/physics_deps", "build/sil_deps",
                                     "ros2_ws/src/so101_arm_bridge", "ros2_ws/src/home_robot_tasks")]


def encode(value):
    return json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    mode = cli.add_mutually_exclusive_group()
    mode.add_argument("--regenerate", action="store_true", help="rebuild and verify only the fingertip file")
    mode.add_argument("--verify", action="store_true", help="check both arms and replay historical positions")
    mode.add_argument("--side", choices=("left", "right"), help="evaluate one simulated arm")
    cli.add_argument("--q-rad", nargs=6, type=float, help="six absolute model angles in profile order")
    cli.add_argument("--lift-m", type=float, help="travel above lower stop")
    cli.add_argument("--rack-width-m", type=float, help="total symmetric rack opening in metres")
    args = cli.parse_args()
    fields = (args.q_rad, args.lift_m, args.rack_width_m)
    if any((v is not None) != bool(args.side) for v in fields):
        cli.error("supply --side, --q-rad, --lift-m and --rack-width-m together")

    from tools.lib.fingertip_calibration import PROFILE, build_fingertips, load_fingertips
    if args.regenerate or args.verify:
        from so101_arm_bridge.hardware_profile import load_profile
        from tools.lib.finray import Upgrade
        from tools.lib.fingertip_checks import verify_fingertips
        from tools.lib.physics_scene import PROFILE as MOTORS, build_scene
        import mujoco as mj

        with tempfile.TemporaryDirectory() as folder:
            build_scene(Path(folder), load_profile(MOTORS), upgrade=Upgrade())
            model = mj.MjModel.from_xml_path(str(Path(folder)/"scene.xml"))
            if args.regenerate:
                candidate = Path(folder)/PROFILE.name
                candidate.write_text(encode(build_fingertips(model))+"\n", encoding="utf-8")
                result = verify_fingertips(model, load_fingertips(candidate))
                PROFILE.write_bytes(candidate.read_bytes())
            else:
                result = verify_fingertips(model)
    else:
        cal = load_fingertips()
        result = cal.record
        if args.side:
            points = cal.points(args.side, args.q_rad, args.lift_m, args.rack_width_m)
            result = dict(calibration_id=cal.record["calibration_id"], frame="base_link", side=args.side,
                          motion_authorized=False, physical_validation_passed=False,
                          neutral_xyz_m={key: v.tolist() for key, v in points.items()})
    print(encode(result))


if __name__ == "__main__":
    try:
        main()
    except (OSError, ImportError, ValueError, KeyError, TypeError, RuntimeError) as exc:
        sys.exit(f"FAIL · {exc}")
