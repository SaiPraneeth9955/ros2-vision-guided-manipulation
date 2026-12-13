#!/usr/bin/env python3
"""Restart Gazebo for each fixed scenario and preserve every trial and launch log."""

import argparse
import json
from math import dist
import os
from pathlib import Path
import signal
import subprocess
import sys


CASES = {
    "nominal": [],
    "offset": ["cube_x:=0.40", "cube_y:=-0.235"],
    "obstacle": ["obstacle:=true", "cube_x:=0.51", "cube_y:=-0.15"],
    "out_of_region": ["cube_x:=0.69", "cube_y:=-0.23"],
    "missing_perception": ["perception:=false"],
}


def expected_outcome(case, folder):
    summary = folder / "summary.json"
    if not summary.exists():
        return False
    trial = json.loads(summary.read_text())
    initial = trial["initial_ground_truth"].get("xyz_m")
    final = trial["final_ground_truth"].get("xyz_m")
    if initial is None or final is None:
        return False
    tracking = folder / "tracking.csv"
    has_tracking = tracking.exists() and len(tracking.read_text().splitlines()) > 1
    if case == "out_of_region":
        reason = "outside the configured pick region"
    elif case == "missing_perception":
        reason = "Timed out waiting for a fresh camera detection"
    else:
        return (trial["status"] == "succeeded" and has_tracking
                and dist(initial, final) > .07
                and dist(final[:2], [.47, .22]) <= .045 and abs(final[2] - .296) <= .026)
    return (trial["status"].startswith("failed: detect:") and reason in trial["status"]
            and not has_tracking and dist(initial, final) < .005)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--cases", choices=CASES, nargs="+", default=list(CASES))
    parser.add_argument("--rviz", action="store_true")
    parser.add_argument("--assert-outcomes", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    failed = []
    for index, case in enumerate(args.cases):
        env = os.environ | {
            "GZ_PARTITION": f"vision_arm_{os.getpid()}_{index}",
            "ROS_DOMAIN_ID": str(61 + index),
            "ROS_LOG_DIR": str((args.output / f"{case}_ros_logs").resolve()),
        }
        (args.output / f"{case}_config.json").write_text(json.dumps(CASES[case]) + "\n",
                                                       encoding="utf-8")
        with (args.output / f"{case}_launch.log").open("w", encoding="utf-8") as log:
            process = subprocess.Popen(
                ["ros2", "launch", "vision_arm", "workcell.launch.py",
                 f"rviz:={'true' if args.rviz else 'false'}", *CASES[case]],
                env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
            )
            try:
                command = ["ros2", "run", "vision_arm", "record_trial", str(args.output / case)]
                try:
                    result = subprocess.run(command, env=env, timeout=160, check=False)
                    code = result.returncode
                except subprocess.TimeoutExpired:
                    code = 124
                print(f"{case}: recorder exit {code}", file=sys.stderr)
                if code or not expected_outcome(case, args.output / case):
                    failed.append(case)
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    try:
                        process.wait(timeout=12)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
    print("Scenarios outside expected outcomes:", ", ".join(failed) if failed else "none")
    if args.assert_outcomes and failed:
        sys.exit(1)


if __name__ == "__main__":
    main()
