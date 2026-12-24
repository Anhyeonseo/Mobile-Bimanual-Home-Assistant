"""Validate the tracker records before publishing. Standard library only."""

import argparse
import json
import re
import sys
from datetime import datetime
from pathlib import Path

RECORDS = Path(__file__).resolve().parents[1] / "_data" / "records"
ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
ROOT_IDS = {"E00", "R0"}
EVENT = "type id experiment at commit "
FIELDS = {
    "experiment": "type id parent title question setup comparison metrics protocol",
    "run": EVENT + "env operator",
    "issue": EVENT + "title",
    "update": EVENT + "issue status note",
}


def unique_fields(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate field {key!r}")
        result[key] = value
    return result


def check_fields(r):
    kind = r.get("type")
    if not isinstance(kind, str) or kind not in FIELDS:
        raise ValueError("expected type experiment, run, issue or update")
    required = set(FIELDS[kind].split())
    optional = {"note"} if kind in ("run", "issue") else set()
    if kind == "experiment":
        optional.update(("number", "lane", "body", "status"))
        if r.get("id") not in ROOT_IDS:
            optional.update(("question", "setup", "comparison", "metrics", "protocol",
                             "layout", "goal", "relation", "evidence"))
            required -= optional
    elif kind == "run":
        optional.update(("method", "change", "config"))
        if "result" in r:
            required.add("result")
        else:
            required.update(("protocol", "successes", "trials"))
            optional.add("checks")
    missing, extra = required - r.keys(), r.keys() - required - optional
    if missing or extra:
        raise ValueError(f"missing fields {sorted(missing)}, unexpected fields {sorted(extra)}")

    for key, value in r.items():
        if key == "parent" and r["id"] in ROOT_IDS:
            if value is not None:
                raise ValueError(f"{r['id']} must have a null parent")
        elif key == "number":
            if not isinstance(value, str) or not ID.fullmatch(value):
                raise ValueError("number must be a valid display ID")
        elif key == "lane":
            if value not in ("main", "side"):
                raise ValueError("lane must be main or side")
            if r["id"] in ROOT_IDS and value != "main":
                raise ValueError(f"{r['id']} must be on the main lane")
        elif key == "relation":
            if value != "derived":
                raise ValueError("unknown experiment relation")
        elif key == "layout":
            if value != "freeform":
                raise ValueError("layout must be freeform")
        elif key == "evidence":
            if r.get("layout") != "freeform" or value != f"evidence/{r['id']}/index.html":
                raise ValueError("evidence must be the experiment's relative evidence page")
        elif key in ("setup", "metrics"):
            if not isinstance(value, list) or not value or not all(
                isinstance(v, str) and v.strip() for v in value
            ):
                raise ValueError(f"{key} must be a nonempty list of nonempty strings")
        elif key in ("successes", "trials", "checks"):
            if type(value) is not int or value < (1 if key == "trials" else 0):
                raise ValueError(f"invalid count for {key}")
        elif not isinstance(value, str) or (
            not value.strip()
            and key != "body"
            and not (key == "note" and kind in ("run", "issue"))
            and not (key == "operator" and r.get("env") == "sim")
        ):
            raise ValueError(f"{key} must be a string with a value")

    if kind != "experiment":
        if not re.fullmatch(r"[a-f0-9]{40}", r["commit"]):
            raise ValueError("commit must be a full lowercase Git SHA")
        if not re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d+)?(?:Z|\+00:00)", r["at"]):
            raise ValueError("at must be UTC, e.g. 2026-12-17T09:15:00Z")
        datetime.fromisoformat(r["at"].replace("Z", "+00:00"))
    if kind == "run":
        if r["env"] not in ("sim", "real"):
            raise ValueError("env must be sim or real")
        if "result" not in r and r["successes"] > r["trials"]:
            raise ValueError("successes exceeds trials")
    if kind == "update" and r["status"] not in ("open", "retest", "verified"):
        raise ValueError("status must be open, retest or verified")


def validate(directory=RECORDS):
    rows, errors, seen = {}, [], set()
    for path in sorted(directory.glob("*.json")):
        try:
            r = json.loads(path.read_text(encoding="utf-8"), object_pairs_hook=unique_fields)
            if not isinstance(r, dict) or not isinstance(r.get("id"), str) or not ID.fullmatch(r["id"]):
                raise ValueError("expected a single record with a valid id")
            key = r["id"]
            if key in seen:
                errors.append(f"{path.name}: duplicate id {key}")
            seen.add(key)
            if key != path.stem:
                raise ValueError(f"id {key} must match filename")
            check_fields(r)
            if "evidence" in r and not (directory.parent.parent / r["evidence"]).is_file():
                raise ValueError("evidence page is missing")
            rows[key] = r
        except (ValueError, OSError, RecursionError) as exc:
            errors.append(f"{path.name}: {exc}")

    parents = {k: r["parent"] for k, r in rows.items() if r["type"] == "experiment"}
    if "E00" not in parents:
        errors.append("missing root experiment E00")
    numbers, main_children = {}, {}
    for key, parent in parents.items():
        number = rows[key].get("number", key)
        previous = numbers.setdefault(number.casefold(), key)
        if previous != key:
            errors.append(f"{key}.json: duplicate display number {number!r} with {previous}")
        if parent is not None and rows[key].get("lane") == "main":
            previous = main_children.setdefault(parent, key)
            if previous != key:
                errors.append(f"{parent}: multiple main children {previous} and {key}")
            if rows.get(parent, {}).get("lane") == "side":
                errors.append(f"{key}.json: main child of side parent {parent}")

    for key, r in rows.items():
        for field, target in (("parent", "experiment"), ("experiment", "experiment"), ("issue", "issue")):
            ref = r.get(field)
            if ref is not None and rows.get(ref, {}).get("type") != target:
                errors.append(f"{key}.json: {field} refers to missing {target} {ref!r}")
            elif field == "issue" and ref and rows[ref]["experiment"] != r["experiment"]:
                errors.append(f"{key}.json: issue belongs to another experiment")

    done = set()
    for key in parents:
        chain = set()
        while key in parents and key not in done:
            if key in chain:
                errors.append(f"{key}.json: parent cycle")
                break
            chain.add(key)
            key = parents[key]
        done.update(chain)
    return errors


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", nargs="?", type=Path, default=RECORDS)
    directory = parser.parse_args().directory
    errors = validate(directory)
    if errors:
        print(f"Validation failed ({len(errors)} errors)", *errors, sep="\n", file=sys.stderr)
        return 1
    print(f"Validated {len(list(directory.glob('*.json')))} tracker records.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
