import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import check


class TrackerCheck(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.records = Path(tmp.name)
        self.root = json.loads((check.RECORDS / "E00.json").read_text(encoding="utf-8"))
        self.root.pop("number", None)
        self.root.pop("lane", None)
        self.root.pop("body", None)
        event = dict(experiment="E01", at="2026-12-17T12:00:00Z", commit="a" * 40)
        self.rows = [
            self.root, dict(self.root, id="E01", parent="E00"),
            dict(event, type="run", id="R1", env="sim", protocol="box-search-v1",
                 method="memory", change="add baseline", successes=1, trials=2,
                 checks=4, operator="", config="sim-v1"),
            dict(event, type="issue", id="I1", title="Lost track"),
            dict(event, type="update", id="U1", issue="I1", status="retest", note="New filter"),
        ]
        for row in self.rows:
            self.write(row)

    def write(self, row):
        (self.records / (row["id"] + ".json")).write_text(json.dumps(row), encoding="utf-8")

    def test_valid(self):
        self.write(dict(self.rows[2], env="real", operator="J1", at="2026-12-17T12:01:00.5+00:00"))
        self.assertEqual(check.validate(self.records), [])

    def test_streamlined_forms(self):
        child = dict(type="experiment", id="E01", parent="E00", title="Baseline")
        self.write(child)
        self.write(dict(child, id="E02", parent="E01", question="Does occlusion change the result?"))
        run = {k: v for k, v in self.rows[2].items() if k not in ("method", "change", "config", "checks")}
        self.write(run)
        self.write(dict(run, id="R2", env="real", operator="J1", checks=0))
        self.assertEqual(check.validate(self.records), [])
        for record in (self.root, child, run, *self.rows[3:]):
            for field in record:
                with self.subTest(record=record["id"], omitted=field), self.assertRaises(ValueError):
                    check.check_fields({k: v for k, v in record.items() if k != field})

    def test_optional_fields_validated_if_present(self):
        for index, changes in (
            (1, {"question": " "}), (1, {"setup": [""]}), (1, {"comparison": ""}),
            (1, {"metrics": []}), (1, {"protocol": None}), (2, {"checks": None}),
            (2, {"method": ""}), (2, {"change": " "}), (2, {"config": None}),
            (3, {"commit": "abcd"}), (4, {"commit": "abcd"}),
        ):
            with self.subTest(index=index, changes=changes), self.assertRaises(ValueError):
                check.check_fields(dict(self.rows[index], **changes))

    def test_relation(self):
        check.check_fields(dict(self.rows[1], relation="derived"))
        for row in (dict(self.rows[1], relation="unrecognized"), dict(self.root, relation="derived")):
            with self.assertRaises(ValueError):
                check.check_fields(row)

    def test_evidence_path(self):
        child = dict(type="experiment", id="E01", parent="E00", title="Baseline", layout="freeform")
        check.check_fields(dict(child, evidence="evidence/E01/index.html"))
        for path in ("../index.html", "evidence/E02/index.html", "https://example.org/index.html"):
            with self.subTest(path=path), self.assertRaises(ValueError):
                check.check_fields(dict(child, evidence=path))

    def test_display_number_and_lane(self):
        self.write(dict(self.root, number="base_0", lane="main"))
        self.write(dict(self.rows[1], number="E00", lane="main"))
        self.write(dict(self.rows[1], id="E02", number="1-a", lane="side"))
        self.write(dict(self.rows[1], id="E03"))
        self.assertEqual(check.validate(self.records), [])
        for value in (None, 1, "", "x.y", "a" * 65, "-a"):
            with self.subTest(number=value), self.assertRaises(ValueError):
                check.check_fields(dict(self.root, number=value))
        for row in (dict(self.root, lane="side"), dict(self.rows[1], lane="other"),
                    dict(self.rows[2], lane="main"), dict(self.rows[3], number="E02")):
            with self.subTest(record=row["id"]), self.assertRaises(ValueError):
                check.check_fields(row)

    def test_duplicate_numbers(self):
        self.write(dict(self.rows[1], number="e00"))
        self.assertIn("duplicate display number", " ".join(check.validate(self.records)))
        self.write(dict(self.root, number="main-1"))
        self.write(dict(self.rows[1], number="MAIN-1"))
        self.assertIn("duplicate display number", " ".join(check.validate(self.records)))

    def test_lane_conflicts(self):
        self.write(dict(self.rows[1], lane="main"))
        self.write(dict(self.rows[1], id="E02", lane="main"))
        self.assertIn("multiple main children", " ".join(check.validate(self.records)))
        self.write(dict(self.rows[1], lane="side"))
        self.write(dict(self.rows[1], id="E02", parent="E01", lane="main"))
        self.assertIn("main child of side parent", " ".join(check.validate(self.records)))
        self.write(dict(self.rows[1], id="E02", parent="E01"))
        self.assertEqual(check.validate(self.records), [])

    def test_freeform_child(self):
        child = dict(type="experiment", id="E01", parent="E00", title="Scene capture",
                     layout="freeform", goal="Inspect reconstruction", body="", status="Planned")
        self.write(child)
        self.write(dict(child, id="E02", parent="E01", body="Record observations."))
        self.assertEqual(check.validate(self.records), [])
        for changes in ({"layout": "other"}, {"goal": " "}, {"status": ""}, {"body": None}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                check.check_fields(dict(child, **changes))
        for field in ("layout", "goal"):
            with self.subTest(field=field), self.assertRaises(ValueError):
                check.check_fields(dict(self.root, **{field: child[field]}))

    def test_independent_drawer_root(self):
        root = json.loads((check.RECORDS / "R0.json").read_text(encoding="utf-8"))
        self.write(root)
        self.assertEqual(check.validate(self.records), [])
        for changes in ({"parent": "E00"}, {"lane": "side"}, {"relation": "derived"},
                        {"status": ""}, {"setup": []}, {"layout": "freeform"}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                check.check_fields(dict(root, **changes))

    def test_markdown_body_for_all_experiments(self):
        for experiment in self.rows[:2]:
            self.write(dict(experiment, body="## 결과\n\n![장면](evidence/E01/graph-before.png)"))
            check.check_fields(dict(experiment, body=""))
            for value in (None, 12, [], {}):
                with self.subTest(id=experiment["id"], value=value), self.assertRaises(ValueError):
                    check.check_fields(dict(experiment, body=value))
        self.assertEqual(check.validate(self.records), [])
        for event in self.rows[2:]:
            with self.assertRaises(ValueError):
                check.check_fields(dict(event, body="experiment only"))

    def test_text_only_run(self):
        run = dict(type="run", id="R1", experiment="E01", at="2026-12-17T12:00:00Z",
                   commit="a" * 40, env="sim", operator="", result="Box was occluded.")
        self.write(run)
        self.write(dict(run, id="R2", env="real", operator="J1"))
        self.assertEqual(check.validate(self.records), [])
        for field in run:
            with self.subTest(omitted=field), self.assertRaises(ValueError):
                check.check_fields({k: v for k, v in run.items() if k != field})
        for changes in ({"result": " "}, {"result": 1}, {"env": "real"}, {"commit": "abcd"},
                        {"protocol": "box-search-v1"}, {"successes": 1}, {"trials": 1}, {"checks": 0}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                check.check_fields(dict(run, **changes))

    def test_invalid_fields_and_references(self):
        for index, changes in (
            (0, {"parent": "E01"}), (0, {"question": None}), (0, {"metrics": "a"}),
            (0, {"setup": []}), (1, {"parent": None}), (1, {"parent": "E99"}),
            (2, {"successes": 3}), (2, {"checks": -1}), (2, {"checks": True}),
            (2, {"trials": 0}), (2, {"env": "real"}), (2, {"env": "other"}),
            (2, {"commit": "abc"}), (2, {"commit": "B" * 40}), (2, {"config": " "}),
            (2, {"at": "2026-02-31T00:00:00Z"}), (2, {"at": "2026-02-01T00:00:00"}),
            (2, {"note": 3}), (2, {"extra": "x"}), (3, {"experiment": "R1"}),
            (3, {"type": []}), (4, {"note": ""}), (4, {"issue": "I2"}),
            (4, {"issue": "E00"}), (4, {"status": "closed"}),
        ):
            with self.subTest(index=index, changes=changes):
                self.write(dict(self.rows[index], **changes))
                self.assertTrue(check.validate(self.records))
                self.write(self.rows[index])

    def test_cycle(self):
        self.write(dict(self.root, id="E01", parent="E02"))
        self.write(dict(self.root, id="E02", parent="E01"))
        self.assertIn("cycle", " ".join(check.validate(self.records)))

    def test_bad_files_and_exit_code(self):
        for name, content in {
            "A": "[]", "B": "{", "C": '{"id":"C","id":"C"}', "D": '{"id":"D"}',
            "copy": json.dumps(self.root), "bad.id": json.dumps(dict(self.root, id="bad.id")),
        }.items():
            (self.records / f"{name}.json").write_text(content, encoding="utf-8")
        result = subprocess.run([sys.executable, check.__file__, str(self.records)],
                                capture_output=True, text=True)
        self.assertEqual(result.returncode, 1)
        for message in ("A.json", "B.json", "duplicate field", "D.json", "duplicate id",
                        "must match filename", "bad.id.json"):
            self.assertIn(message, result.stderr)


if __name__ == "__main__":
    unittest.main()
