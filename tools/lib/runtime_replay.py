"""Bundle a runtime trace into a portable, read-only HTML report."""
from __future__ import annotations

import json
import math
from pathlib import Path


def _vector(value, length, name):
    if (not isinstance(value, (list, tuple)) or len(value) != length
            or any(type(x) not in (int, float) or not math.isfinite(x) for x in value)):
        raise ValueError(f"{name} must contain {length} finite SI values")
    return list(value)


def _text(value, name):
    if not isinstance(value, str):
        raise ValueError(f"{name} must be a string")
    return value


def _public_fields(report):
    # Only copy presentation data. Transport details and private configuration
    # sometimes share the same dictionary as the replay inputs.
    crc = report["profile_crc32"]
    if type(crc) is not int or not 0 <= crc <= 0xFFFFFFFF:
        raise ValueError("profile_crc32 must be an unsigned 32-bit integer")
    names = report["axis_names"]
    if (not isinstance(names, (list, tuple)) or len(names) != 18
            or any(not isinstance(s, str) or not s.strip() for s in names)
            or len(set(names)) != 18):
        raise ValueError("axis_names must contain 18 distinct names")
    checks = []
    for check in report["checks"]:
        if type(check["passed"]) is not bool:
            raise ValueError("passed must be a boolean")
        checks.append(dict(name=_text(check["name"], "name"), passed=check["passed"],
                           detail=_text(check["detail"], "detail")))
    trace = []
    for frame in report["trace"]:
        stamp = frame["t_ms"]
        if type(stamp) is not int or not 0 <= stamp < 2**53 or (trace and stamp < trace[-1]["t_ms"]):
            raise ValueError("t_ms must be a nondecreasing nonnegative integer")
        trace.append(dict(t_ms=stamp, kind=_text(frame["kind"], "kind"),
                          command=_vector(frame["command"], 18, "command"),
                          measured=_vector(frame["measured"], 18, "measured"),
                          pose=_vector(frame["pose"], 3, "pose"),
                          state=_text(frame["state"], "state")))
    return dict(profile_crc32=crc, axis_names=names, checks=checks, trace=trace)


def write_replay(path: Path, report: dict) -> None:
    """Validate and save an offline report. Empty traces retain failed checks."""
    data = json.dumps(_public_fields(report), ensure_ascii=False, allow_nan=False,
                      separators=(",", ":"))
    # Script elements have raw-text parsing even for type=application/json.
    data = data.replace("&", r"\u0026").replace("<", r"\u003c").replace(">", r"\u003e")
    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(template.replace("__REPLAY_DATA__", data), encoding="utf-8")
