"""Independent held-out observations for the offline elbow-roll profile.

All positions refer to the same base frame, distances are metres and angles
are radians. The evaluator never fits parameters or approves motion. Supply
observations from a separate measuring device, not the model being checked.
"""

from __future__ import annotations

import math

import numpy as np

from .upgrade_calibration import optical_to_base, tcp_pose


def _identifier(value, name):
    if not isinstance(value, str) or not value.strip() or value != value.strip():
        raise ValueError(f"{name} requires a nonempty identifier without surrounding spaces")
    return value


def template(profile):
    """Create a blank document bound to the current calibration.

    Each session requires a unique id and at least one measurement. For example,
    a session with all four kinds of measurements could look like this::

        {"id": "bench-01",
         "camera": [{"optical_xyz_m": [0, 0, 0.4], "base_xyz_m": [0.4, 0, 0.6]}],
         "lift": [{"raw_delta": -2000, "observed_travel_m": 0.042}],
         "tcp": [{"side": "left", "q_rad": [0, 0, 0, 0, 0, 0], "lift_m": 0.2,
                  "base_xyz_m": [0.46, 0.16, 0.68],
                  "base_from_tcp_rotation": [[1,0,0], [0,1,0], [0,0,1]]}],
         "jaw": [{"side": "right", "unloaded_width_m": 0.04, "observed_gap_m": 0.039}]}

    Omit unused groups and unmeasured TCP rotations. For lift travel, use
    signed end-minus-start differences in unwrapped counts and metres along
    the lift axis. TCP angles are absolute in model order (pan, lift, elbow,
    elbow roll, wrist pitch, wrist roll). Jaw widths are unloaded references
    and independently measured inner gaps, never a loaded encoder estimate.
    """
    calibration_id = _identifier(profile.get("calibration_id"), "calibration_id")
    return dict(schema_version=1, calibration_id=calibration_id, sessions=[])


def _fields(row, required, optional=()):
    if (not isinstance(row, dict) or not set(required) <= row.keys()
            or row.keys() - set(required) - set(optional)):
        raise ValueError(f"expected fields {sorted(required)}, optional {sorted(optional)}")


def _number(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return float(value)


def _vector(values, count):
    if not isinstance(values, list) or len(values) != count:
        raise ValueError(f"expected an array with {count} entries")
    return [_number(v) for v in values]


def _rotation(rows):
    if not isinstance(rows, list) or len(rows) != 3:
        raise ValueError("expected 3x3 base_from_tcp_rotation")
    matrix = np.array([_vector(row, 3) for row in rows])
    # Check representation, not whether the measured orientation is close
    # to the predicted pose. Reflections are not valid rotations.
    if not np.allclose(matrix.T @ matrix, np.eye(3)) or np.linalg.det(matrix) <= 0:
        raise ValueError("expected a proper rotation matrix")
    return matrix


def _point(predicted, observed):
    observed = _vector(observed, 3)
    residual = np.asarray(predicted, dtype=float) - observed
    return dict(predicted_xyz_m=predicted.tolist(), observed_xyz_m=observed,
                residual_xyz_m=residual.tolist(), error_m=_number(math.hypot(*residual)))


def _distance(predicted, observed):
    delta = _number(float(predicted) - observed)
    return dict(predicted_m=float(predicted), observed_m=observed, residual_m=delta,
                error_m=abs(delta))


def _evaluate_row(profile, kind, row, tips):
    if kind == "camera":
        _fields(row, {"optical_xyz_m", "base_xyz_m"})
        xyz = _vector(row["optical_xyz_m"], 3)
        return kind, _point(optical_to_base(profile, xyz), row["base_xyz_m"])

    if kind == "lift":
        _fields(row, {"raw_delta", "observed_travel_m"})
        if type(row["raw_delta"]) is not int:
            raise ValueError("raw_delta must be an integer count")
        predicted = _number(profile["lift"]["meters_per_count"]) * row["raw_delta"]
        return kind, _distance(predicted, _number(row["observed_travel_m"]))

    if kind == "fingertips":
        _fields(row, {"side", "q_rad", "lift_m", "tip_a_xyz_m", "tip_b_xyz_m",
                      "fingertip_calibration_id"})
        if (tips.profile != profile
                or row["fingertip_calibration_id"] != tips.record["calibration_id"]):
            raise ValueError("different fingertip calibration")
        predicted = tips.midpoint_pose(row["side"], _vector(row["q_rad"], 6), _number(row["lift_m"]))
        a, b = (np.array(_vector(row[key], 3)) for key in ("tip_a_xyz_m", "tip_b_xyz_m"))
        result = _point(predicted[:3, 3], ((a+b)/2).tolist())
        result["observed_tip_gap_m"] = float(np.linalg.norm(a-b))
        result["fingertip_calibration_id"] = row["fingertip_calibration_id"]
        return row["side"] + "_tip_midpoint", result

    if kind == "jaw":
        _fields(row, {"side", "unloaded_width_m", "observed_gap_m"})
    else:
        _fields(row, {"side", "q_rad", "lift_m", "base_xyz_m"}, {"base_from_tcp_rotation"})
    side = row["side"]
    if side not in ("left", "right"):
        raise ValueError("expected side left or right")
    if kind == "jaw":
        width, gap = _number(row["unloaded_width_m"]), _number(row["observed_gap_m"])
        if min(width, gap) < 0:
            raise ValueError("unloaded widths and measured gaps cannot be negative")
        return side + "_jaw", _distance(width, gap)

    pose = np.asarray(tcp_pose(profile, side, _vector(row["q_rad"], 6),
                               _number(row["lift_m"])), dtype=float)
    if pose.shape != (4, 4) or not np.isfinite(pose).all():
        raise ValueError("invalid predicted TCP transform")
    result = _point(pose[:3, 3], row["base_xyz_m"])
    if "base_from_tcp_rotation" in row:
        relative = pose[:3, :3].T @ _rotation(row["base_from_tcp_rotation"])
        # Use both sine and cosine to retain resolution near zero and pi.
        skew = relative - relative.T
        sine2 = math.hypot(skew[2, 1], skew[0, 2], skew[1, 0])
        result["angle_error_rad"] = math.atan2(sine2, float(np.trace(relative)) - 1.)
    return side + "_tcp", result


def _stats(values, unit):
    n = len(values)
    return {"count": n,
            "mean_" + unit: math.fsum(v / n for v in values) if n else None,
            "rms_" + unit: math.hypot(*(v / math.sqrt(n) for v in values)) if n else None,
            "max_" + unit: max(values, default=None)}


def evaluate(profile, observations):
    """Compute prediction-minus-measurement residuals without modifying inputs.

    Group statistics use error magnitudes. Missing groups have zero count and
    null statistics. Report the angular distance only for oriented TCP rows.
    """
    header = template(profile)
    _fields(observations, header.keys())
    if type(observations["schema_version"]) is not int or observations["schema_version"] != 1:
        raise ValueError("unsupported observation schema_version")
    if observations["calibration_id"] != header["calibration_id"]:
        raise ValueError("observations refer to a different calibration_id")
    sessions = observations["sessions"]
    if not isinstance(sessions, list) or not sessions:
        raise ValueError("at least one measured session is required")

    kinds = ("camera", "lift", "tcp", "jaw", "fingertips")
    rows = {k: [] for k in ("camera", "lift", "left_tcp", "right_tcp", "left_jaw", "right_jaw",
                            "left_tip_midpoint", "right_tip_midpoint")}
    tips = None
    seen = set()
    for session in sessions:
        _fields(session, {"id"}, kinds)
        name = _identifier(session["id"], "session id")
        if name in seen:
            raise ValueError(f"duplicate session id {name}")
        seen.add(name)
        count = 0
        for kind in kinds:
            measurements = session.get(kind, [])
            if not isinstance(measurements, list):
                raise ValueError(f"{name}.{kind} must be an array")
            for index, row in enumerate(measurements):
                try:
                    if kind == "fingertips" and tips is None:
                        from .fingertip_calibration import load_fingertips
                        tips = load_fingertips()
                    group, result = _evaluate_row(profile, kind, row, tips)
                except (ValueError, OverflowError) as exc:
                    raise ValueError(f"{name}.{kind}[{index}] — {exc}") from exc
                rows[group].append(dict(session_id=name, index=index, **result))
                count += 1
        if not count:
            raise ValueError(f"session {name} has no observations")

    groups = {}
    for name, items in rows.items():
        group = dict(rows=items, **_stats([r["error_m"] for r in items], "m"))
        if name.endswith("_tcp"):
            group["orientation"] = _stats([r["angle_error_rad"] for r in items
                                            if "angle_error_rad" in r], "rad")
        groups[name] = group
    return dict(schema_version=1, calibration_id=header["calibration_id"],
                session_count=len(sessions), measurement_count=sum(map(len, rows.values())),
                residual_convention="predicted - observed", groups=groups,
                motion_authorized=False, calibration_updated=False)
