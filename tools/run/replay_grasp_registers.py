#!/usr/bin/env python3
"""Read only the time-ordered motor CSV. Standard library, no simulator or labels."""
from __future__ import annotations

import argparse
import csv
from itertools import groupby
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/"ros2_ws/src/so101_arm_bridge"))
from so101_arm_bridge.grasp_observer import Feedback, GraspObserver, IDS, MODES


def replay(source, mode):
    columns = ["trial","received_ms",*(f"position_{j}" for j in IDS)]
    current = [f"current_{j}" for j in IDS]
    reader = csv.DictReader(source)
    if not (reader.fieldnames == columns+current or
            (mode in ("arm_position","jaw_position") and reader.fieldnames == columns)):
        raise ValueError("expected timestamped registers for IDs 6,2,3,4")
    seen = set()
    for trial, rows in groupby(reader, key=lambda row:row["trial"]):
        if trial in seen:
            raise ValueError("one contiguous segment per attempt required")
        seen.add(trial)
        observer = GraspObserver(mode)
        for row in rows:
            if None in row:
                raise ValueError("unexpected extra fields")
            position = tuple(int(row[key]) for key in columns[2:])
            amps = None if reader.fieldnames == columns else tuple(int(row[key]) for key in current)
            observer.update(Feedback(int(row["received_ms"]),position,amps))
        yield trial, observer.state, observer.held_ms, observer.alert_ms


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, nargs="?", default=ROOT/"output/grasp/motor_samples.csv")
    parser.add_argument("--mode", choices=MODES, default="combined")
    args = parser.parse_args()
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("trial","final","held_ms","alert_ms"))
    with args.csv.open(newline="") as f:
        writer.writerows(replay(f,args.mode))


if __name__ == "__main__":
    main()
