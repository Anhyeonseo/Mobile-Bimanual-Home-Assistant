"""Offline archives of the original S2 tape and grasp routes.

Rebuild with python3 tools/lib/tape_archive.py [path/to/home-assistant/output].
Only reconstruction needs the sibling workspace. No middleware or controller access.
Row zero is the observed anchor. Remaining rows are original scheduled commands,
not measured motion. Runtime state confirms arrival, not physical contact or pickup.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data/g474-orin-sim"
ARCHIVE = DATA / "tape_paths.npz"
S2 = ROOT / "config/home_assistant/s2_coordinates.development.json"
JOINTS = ("base", "shoulder", "elbow", "wrist_flex", "wrist_roll", "gripper")
SIDES = ("left", "right")


def _read(path):
    return json.loads(path.read_bytes())


def _sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _check(ok, context):
    if not ok:
        raise ValueError(f"invalid archived route: {context}")


def _outcome(directory, digest):
    # An execute.json digest alone records a request, not execution.
    state = next((directory / f for f in ("runtime-state.json", "state.json")
                  if (directory / f).is_file()), None)
    if state is None:
        return dict(execution="unconfirmed", status="NO_RUNTIME_STATE", state_file=None)
    log = _read(state)
    commands = log["hover_trajectory_commands"]
    status = log["status"]
    if commands:
        _check(log.get("route_sha256") == digest, state)
    result = dict(status=status, state_file=state.name, state_sha256=_sha(state),
                  trajectory_commands=commands, events=log["events"],
                  stop_confirmed=log.get("stop_confirmed"))
    if status == "TAPE_POINT_REACHED":
        joints = log["arrival"]["joints"]
        _check(commands == 1 and joints["status_code"] == 0 and
               joints["present_mask"] == 4095 and len(joints["positions_urad"]) == 12, state)
        result.update(execution="reached", arrival_positions_urad=joints["positions_urad"])
    else:
        _check(status == "FAILED", state)
        result.update(execution="fault", error=log["error"].split(": ", 1)[0],
                      stop_error=log.get("stop_error"))
    return result


def _extract(directory, profile, anchor_hash):
    route_path = directory / "route.json"
    route = _read(route_path)
    digest = _sha(route_path)
    anchor = directory / "capture/anchor.json"
    pose = _read(anchor)
    original = _read(directory / "capture/profile.json")
    joints = pose["joints"]
    _check(route["anchor_sha256"] == _sha(anchor) and anchor_hash in (None, _sha(anchor))
           and _read(directory / "execute.json")["sha256"] == digest, directory)
    _check(original["base_profile_id"] == profile["calibration_id"]
           and all(original[k] == profile[k] for k in ("arms", "lift", "geometry_sha256",
                                                       "arm_coordinate_convention")), anchor)
    _check(joints["status_code"] == 0 and joints["present_mask"] == 4095 and
           joints["joint_count"] == 12 and pose["lift"]["fault"] == 0 and
           pose["lift"]["height_um"] / 1e6 == route["lift_m"], anchor)
    points = route["points"]
    ms = np.asarray([0] + [point["offset_ms"] for point in points])
    rad = np.vstack((np.array(joints["positions_urad"]) / 1e6,
                     [point["positions_rad"] for point in points]))
    duration = route["timing"]["duration_s"]
    _check(ms.dtype.kind == "i" and np.all(np.diff(ms) > 0) and ms[-1] / 1000 == duration
           and rad.shape == (len(ms), 12) and np.isfinite(rad).all()
           and np.array_equal(rad[0], rad[1]), route_path)

    task = directory.name.split("-")[0]
    # In tape-02 only, contact-plan.json is a different, later plan.
    plan_name = ("grasp-plan.json" if task == "grasp" else
                 "hover-plan.json" if directory.name.startswith("tape-hover-") else "contact-plan.json")
    plan = _read(directory / plan_name)
    row = dict(task=task, name=f"{task}-{directory.name[-2:]}", capture=directory.name,
               duration_s=duration, lift_m=route["lift_m"], anchor_sha256=route["anchor_sha256"],
               plan_file=plan_name, plan_sha256=_sha(directory / plan_name), route_sha256=digest,
               target_fixed_tip_m=route["target_fixed_tip_m"], **_outcome(directory, digest))
    if task == "tape":
        _check(route["target_fixed_tip_m"] == plan["target_fixed_tip_m"] and
               np.array_equal(rad[0], plan["start_control_rad"]), directory)
        row.update(fixed_lift_m=plan["fixed_lift_m"], lift_reference=plan["lift_reference"],
                   cabinet_bounds_m=plan["cabinet_bounds_m"], goal_tip_m=plan["goal_tip_m"],
                   hover_above_target_m=route.get("hover_above_target_m", 0.0))
    else:
        _check(plan["model_lift_m"] == route["model_lift_m"] and
               plan["close_at_s"] == route["timing"]["close_at_s"] and
               plan["duration_s"] == duration, directory)
        # Grasp routes overload target_fixed_tip_m with the object base, not a TCP.
        row.update(fixed_lift_m=plan["model_lift_m"], cabinet_bounds_m=None, goal_tip_m=None,
                   inner_reference_mm=plan.get("inner_reference_mm"))
        for k in ("object", "width_mm", "open_gap_mm", "close_gap_mm", "open_control_rad",
                  "close_control_rad", "close_at_s", "grasp_center_m", "grasp_tilt_deg",
                  "jaw_opening_dir_xy", "lowest_tip_above_table_mm", "goal_model_rad"):
            row[k] = plan[k]
        opened = np.flatnonzero(np.isclose(rad[:, 5], plan["open_control_rad"], rtol=0, atol=1e-12))
        _check(len(opened) > 0, directory)
        row.update(open_at_s=ms[opened[0]] / 1000, close_start_s=ms[opened[-1]] / 1000)
    return row, ms, rad


def build_archive(source, output=ARCHIVE):
    """Reproduce the lossless NPZ from the 13 indexed tape attempts and grasp 33–40."""
    source = Path(source)
    profile = _read(S2)
    index = _read(DATA / "fingertip_anchors.json")
    _check(index["source_calibration_id"] == profile["calibration_id"] and
           tuple(index["joint_order"]) == JOINTS and tuple(index["side_order"]) == SIDES, S2)
    attempts = [(s["capture"], s["anchor_sha256"]) for s in index["samples"]]
    attempts.extend((f"grasp-execution-20261118-{i}", None) for i in range(33, 41))
    rows, arrays = [], {}
    for capture, digest in attempts:
        row, ms, rad = _extract(source / capture, profile, digest)
        rows.append(row)
        arrays[row["name"] + "_ms"] = ms
        arrays[row["name"] + "_rad"] = rad
    meta = dict(source_calibration_id=profile["calibration_id"], s2_sha256=_sha(S2),
                joint_order=JOINTS, side_order=SIDES, motion_authorized=False, paths=rows)
    np.savez_compressed(output, metadata=np.frombuffer(json.dumps(meta, allow_nan=False).encode(),
                                                       dtype=np.uint8), **arrays)


def load_paths(path=ARCHIVE):
    """Return 21 attempts. All angle matrices are [N,12], left then right, JOINTS order."""
    profile = _read(S2)
    alignment = [profile["arms"][side]["alignment"][joint] for side in SIDES for joint in JOINTS]
    sign = np.array([a["control_to_model_sign"] for a in alignment])
    home = np.array([a["home_model_rad"] for a in alignment])
    with np.load(path, allow_pickle=False) as archive:
        meta = json.loads(archive["metadata"].tobytes())
        _check(meta["s2_sha256"] == _sha(S2) and meta["motion_authorized"] is False and
               tuple(meta["joint_order"]) == JOINTS and tuple(meta["side_order"]) == SIDES, path)
        for row in meta["paths"]:
            key = row["name"]
            ms, rad = archive[key + "_ms"], archive[key + "_rad"]
            _check(ms.ndim == 1 and ms[0] == 0 and np.all(np.diff(ms) > 0)
                   and ms[-1] / 1000 == row["duration_s"] and rad.shape == (ms.size, 12)
                   and np.isfinite(rad).all(), key)
            row.update(offset_ms=ms, control_rad=rad, model_rad=home + rad * sign)
            for k in ("cabinet_bounds_m", "goal_tip_m", "target_fixed_tip_m", "grasp_center_m"):
                if row.get(k) is not None:
                    row[k] = np.asarray(row[k], dtype=float)
    return meta["paths"]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, nargs="?", default=ROOT.parent / "home-assistant/output")
    args = parser.parse_args()
    build_archive(args.source)
    for record in load_paths():
        print(record["name"], record["duration_s"], record["execution"], record["status"])
