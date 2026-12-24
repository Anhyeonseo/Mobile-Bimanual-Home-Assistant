"""Offline wiring contract for the uncalibrated G474 / Orin assembly.

The order defines the host and MCU axis indices. A profile CRC identifies the
requested wiring, not a successful device inventory or permission to move.
"""

from __future__ import annotations

import json
import zlib
from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True)
class Axis:
    name: str
    bus: int
    motor_id: int
    mode: int  # STS3215: 0 position, 1 velocity


@dataclass(frozen=True)
class HardwareProfile:
    axes: tuple[Axis, ...]
    crc32: int
    controller: str
    host: str
    host_baud: int
    servo_baud: int
    servo_model: str
    model_raw: int
    raw_units_per_turn: int
    calibrated: bool
    motion_enabled: bool


_ARM = ("shoulder_pan", "shoulder_lift", "elbow", "elbow_roll",
        "wrist_pitch", "wrist_roll", "gripper")
_ROLES = tuple(
    (f"{side}_{joint}", bus, 0)
    for bus, side in enumerate(("left", "right")) for joint in _ARM
) + tuple((name, 0, 1) for name in ("wheel_0", "wheel_1", "wheel_2", "lift"))

# This schema supports only the existing serial hardware and passive operation.
# A change to either safety flag requires a separate commissioning contract.
_FIXED = {
    "schema_version": 1,
    "controller": "STM32G474RE",
    "host": "Jetson Orin Nano",
    "host_uart": "LPUART1",
    "host_baud": 921600,
    "servo_model": "STS3215",
    "model_raw": 777,
    "servo_baud": 1_000_000,
    "raw_units_per_turn": 4096,
    "buses": {
        "0": {"name": "left_shared", "uart": "USART1"},
        "1": {"name": "right", "uart": "UART4"},
    },
    "calibrated": False,
    "motion_enabled": False,
}


def _unique_object(pairs: list[tuple[str, object]]) -> dict:
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError(f"duplicate JSON key: {key}")
        obj[key] = value
    return obj


def _fields(obj: object, expected: set[str], label: str) -> None:
    if not isinstance(obj, dict):
        raise ValueError(f"{label} must be an object")
    if obj.keys() != expected:
        raise ValueError(f"{label} missing or unknown fields: {sorted(obj.keys() ^ expected)}")


def load_profile(path: str | Path) -> HardwareProfile:
    """Validate a local JSON file without opening a transport or changing IDs."""
    doc = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique_object)
    _fields(doc, set(_FIXED) | {"axes"}, "profile")
    for key, expected in _FIXED.items():
        if type(doc[key]) is not type(expected) or doc[key] != expected:
            raise ValueError(f"unsupported {key}, expected {expected!r}")

    entries = doc["axes"]
    if not isinstance(entries, list) or len(entries) != len(_ROLES):
        raise ValueError(f"axes must contain exactly {len(_ROLES)} entries")
    axes = []
    addresses = {}
    for i, (entry, (name, bus, mode)) in enumerate(zip(entries, _ROLES)):
        _fields(entry, {"name", "bus", "motor_id", "mode"}, f"axes[{i}]")
        if entry["name"] != name:
            raise ValueError(f"axes[{i}] must be {name}")
        for key, expected in (("bus", bus), ("mode", mode)):
            if type(entry[key]) is not int or entry[key] != expected:
                raise ValueError(f"{name} requires {key}={expected}")
        motor_id = entry["motor_id"]
        if type(motor_id) is not int or not 1 <= motor_id <= 253:
            raise ValueError(f"{name} motor_id must be an integer in 1..253")
        address = (bus, motor_id)
        if address in addresses:
            raise ValueError(f"duplicate bus/ID {address} for {addresses[address]} and {name}")
        addresses[address] = name
        axes.append(Axis(name, bus, motor_id, mode))

    canonical = json.dumps(doc, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return HardwareProfile(
        axes=tuple(axes), crc32=zlib.crc32(canonical.encode("utf-8")),
        controller=doc["controller"], host=doc["host"],
        host_baud=doc["host_baud"], servo_baud=doc["servo_baud"],
        servo_model=doc["servo_model"], model_raw=doc["model_raw"],
        raw_units_per_turn=doc["raw_units_per_turn"],
        calibrated=doc["calibrated"], motion_enabled=doc["motion_enabled"],
    )
