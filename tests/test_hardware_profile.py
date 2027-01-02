"""Offline G474 profile and generated MCU table checks. No serial dependencies."""

import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/so101_arm_bridge"))
from so101_arm_bridge.hardware_profile import load_profile

PROFILE = ROOT / "config/robot/g474_orin.json"
GENERATOR = ROOT / "tools/setup/generate_hardware_profile.py"
INCLUDE = ROOT / "firmware/stm32_actuator/include"
HEADER = INCLUDE / "actuator_core/generated_g474_orin.h"


class HardwareProfileTests(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.path = Path(scratch.name) / "profile.json"
        self.output = Path(scratch.name) / "profile.h"
        self.doc = json.loads(PROFILE.read_text(encoding="utf-8"))

    def load(self, doc):
        self.path.write_text(json.dumps(doc), encoding="utf-8")
        return load_profile(self.path)

    def run_generator(self, *args):
        return subprocess.run(
            [sys.executable, "-B", str(GENERATOR), *args], cwd=self.path.parent,
            capture_output=True, text=True, check=False,
        )

    def test_proposed_wiring_and_safety_state(self):
        p = load_profile(PROFILE)
        self.assertIsInstance(p.axes, tuple)
        self.assertEqual((p.controller, p.host), ("STM32G474RE", "Jetson Orin Nano"))
        self.assertEqual((p.host_baud, p.servo_baud), (921600, 1000000))
        self.assertEqual((p.servo_model, p.model_raw, p.raw_units_per_turn), ("STS3215", 777, 4096))
        self.assertIs(p.calibrated, False)
        self.assertIs(p.motion_enabled, False)
        joints = ("shoulder_pan", "shoulder_lift", "elbow", "elbow_roll",
                  "wrist_pitch", "wrist_roll", "gripper")
        expected = [
            (f"{side}_{name}", bus, motor_id, 0)
            for bus, side in enumerate(("left", "right"))
            for name, motor_id in zip(joints, (1, 2, 3, 11, 4, 5, 6))
        ] + [("wheel_0", 0, 7, 1), ("wheel_1", 0, 8, 1),
             ("wheel_2", 0, 9, 1), ("lift", 0, 10, 1)]
        self.assertEqual([(a.name, a.bus, a.motor_id, a.mode) for a in p.axes], expected)

    def test_crc_ignores_json_formatting_but_identifies_wiring(self):
        p = load_profile(PROFILE)
        canonical = json.dumps(self.doc, separators=(",", ":"), sort_keys=True).encode()
        self.assertEqual(p.crc32, zlib.crc32(canonical))
        self.assertEqual(self.load(dict(reversed(self.doc.items()))), p)
        self.doc["axes"][3]["motor_id"] = 12
        self.assertNotEqual(self.load(self.doc).crc32, p.crc32)

    def test_rejects_same_bus_duplicates_including_wheels_and_lift(self):
        for motor_id in (1, 6, 7, 8, 9, 10):
            with self.subTest(motor_id=motor_id), self.assertRaisesRegex(ValueError, "duplicate"):
                self.doc["axes"][3]["motor_id"] = motor_id
                self.load(self.doc)

    def test_rejects_non_integer_unassigned_and_reserved_ids(self):
        for value in (-1, 0, 254, 255, 256, 1.0, True, None, "1"):
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, "motor_id"):
                self.doc["axes"][0]["motor_id"] = value
                self.load(self.doc)

    def test_rejects_role_order_shape_bus_and_mode_errors(self):
        axes = self.doc["axes"]
        for entries in (axes[:-1], axes + [axes[0]], axes[::-1], [axes[1]] + axes[1:],
                        [None] + axes[1:], {}, None):
            with self.subTest(entries=type(entries)), self.assertRaises(ValueError):
                self.load({**self.doc, "axes": entries})
        for index, key, value in (
            (0, "name", "unknown"), (0, "bus", 1), (7, "bus", 0), (14, "bus", 1),
            (0, "bus", False), (0, "mode", 1), (7, "mode", 0.0),
            (14, "mode", True), (17, "mode", 0), (0, "extra", 1),
        ):
            with self.subTest(index=index, key=key, value=value), self.assertRaises(ValueError):
                changed = axes.copy()
                changed[index] = {**axes[index], key: value}
                self.load({**self.doc, "axes": changed})
        for key in axes[0]:
            with self.subTest(missing=key), self.assertRaises(ValueError):
                incomplete = {k: v for k, v in axes[0].items() if k != key}
                self.load({**self.doc, "axes": [incomplete] + axes[1:]})

    def test_rejects_incomplete_or_unauthorized_profiles(self):
        for key in self.doc:
            with self.subTest(missing=key), self.assertRaises(ValueError):
                self.load({k: v for k, v in self.doc.items() if k != key})
        for key, value in (
            ("motion_enabled", True), ("motion_enabled", 0), ("calibrated", True),
            ("controller", "STM32G474"), ("host", "Jetson Orin"),
            ("schema_version", True), ("servo_model", "other"), ("model_raw", 778),
            ("raw_units_per_turn", 4096.0), ("buses", {}), ("extra", 1),
            ("host_baud", 115200), ("servo_baud", 921600),
        ):
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                self.load({**self.doc, key: value})
        with self.assertRaises(ValueError):
            self.load([])
        self.path.write_text('{"axes":[{"bus":0,"bus":1}]}', encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "duplicate JSON key"):
            load_profile(self.path)

    def test_generator_checks_exact_bytes_without_repairing_drift(self):
        result = self.run_generator("--check")
        self.assertEqual(result.returncode, 0, result.stderr)
        args = ["--output", self.output]
        self.assertEqual(self.run_generator(*args, "--check").returncode, 1)
        self.assertFalse(self.output.exists())
        self.assertEqual(self.run_generator(*args).returncode, 0)
        self.assertEqual(self.output.read_bytes(), HEADER.read_bytes())
        self.output.write_bytes(b"stale")
        self.assertEqual(self.run_generator(*args, "--check").returncode, 1)
        self.assertEqual(self.output.read_bytes(), b"stale")
        self.path.write_text("{}", encoding="utf-8")
        self.assertNotEqual(self.run_generator(*args, "--profile", self.path).returncode, 0)
        self.assertEqual(self.output.read_bytes(), b"stale")

    @unittest.skipUnless(shutil.which("cc"), "requires a native C compiler")
    def test_c_table_matches_each_host_axis(self):
        p = load_profile(PROFILE)
        program = """
#include <actuator_core/generated_g474_orin.h>
#include <actuator_core/generated_g474_orin.h>
#include <stdio.h>
_Static_assert(!G474_CALIBRATED && !G474_MOTION_ENABLED, "passive hardware only");
int main(void) {
    printf("%lu\\n", (unsigned long)G474_PROFILE_CRC32);
    for (unsigned i = 0; i < G474_AXIS_COUNT; ++i)
        printf("%d %d %d\\n", g474_axes[i].bus, g474_axes[i].motor_id, g474_axes[i].mode);
    return 0;
}
"""
        binary = self.path.parent / "print_axes"
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(INCLUDE),
                        "-x", "c", "-", "-o", str(binary)], input=program, text=True, check=True)
        rows = subprocess.check_output([str(binary)], text=True).splitlines()
        self.assertEqual(rows, [str(p.crc32)] + [f"{a.bus} {a.motor_id} {a.mode}" for a in p.axes])


if __name__ == "__main__":
    unittest.main()
