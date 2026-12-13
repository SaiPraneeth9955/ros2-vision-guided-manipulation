#!/usr/bin/env python3
"""Summarize retained benchmark rows; optionally render telemetry plots."""

import argparse
import csv
import json
from pathlib import Path
from statistics import median, quantiles
from math import dist


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def distribution(data):
    values = list(data)
    if not values:
        return {}
    summary = {"n": len(values), "median": median(values), "max": max(values)}
    if len(values) >= 20:
        summary["p95"] = quantiles(values, n=20, method="inclusive")[-1]
    return summary


def workcell_metrics(folder):
    metrics = folder / "metrics.csv"
    if not metrics.exists():
        return {}
    with metrics.open(newline="", encoding="utf-8") as handle:
        rows = list(csv.reader(handle))
    plans = [r for r in rows if r[0] == "planning"]
    tracking = [r for r in rows if r[0] == "tracking"]
    paths = [r for r in rows if r[0] == "trajectory"]
    if not plans and not tracking and not paths:
        return {}
    joint_times = [float(r["stamp_s"]) for r in read_csv(folder / "joints.csv")
                   if r["joint"] == "joint_1"]
    periods = [second - first for first, second in zip(joint_times, joint_times[1:])
               if second > first]
    return {
        "planning_attempts": len(plans),
        "planning_successes": sum(int(p[3]) == 1 for p in plans),
        "planning_wall_ms": distribution(float(p[2]) for p in plans),
        "optimization_wall_ms": distribution(float(p[2]) for p in paths),
        "command_sim_s": sum(float(p[12]) for p in paths),
        "tracking_stages": len(tracking),
        "max_tracking_rmse_rad": max((float(r[4]) for r in tracking if r[4]), default=None),
        "max_endpoint_joint_error_rad": max((float(r[5]) for r in tracking), default=None),
        "max_endpoint_tcp_error_m": max((float(r[6]) for r in tracking), default=None),
        "joint_feedback_period_sim_s": distribution(periods),
    }


def summarize(results):
    numerical = results / "numerical" / "benchmark.csv"
    report = {}
    if numerical.exists():
        rows = read_csv(numerical)
        samples = [r for r in rows if r["seed_kind"] == "near"]
        report["numerical"] = {
            "fk_max_m": max(float(r["fk_m"]) for r in samples),
            "fk_max_rad": max(float(r["fk_rad"]) for r in samples),
            "jacobian_max_abs": max(float(r["jacobian_max_abs"]) for r in samples),
            "gravity_peak_nm": distribution(float(r["gravity_peak_nm"]) for r in samples),
            "dynamic_peak_nm": distribution(float(r["dynamic_peak_nm"]) for r in samples),
            "max_effort_ratio": max(float(r["effort_ratio"]) for r in samples),
            "ik": {},
            "optimization": read_csv(numerical.with_name("benchmark.csv.optimization.csv")),
        }
        for seed in ["near", "home", "unreachable"]:
            trials = [r for r in rows if r["seed_kind"] == seed]
            solved = [r for r in trials if r["ik_ok"] == "1"]
            report["numerical"]["ik"][seed] = {
                "attempts": len(trials), "solved": len(solved),
                "kdl_solved_in_joint_limits": (
                    sum(r["kdl_lma_ok"] == "1" for r in trials) if seed != "unreachable" else None
                ),
                "wall_us": distribution(float(r["ik_us"]) for r in trials),
                "position_m": distribution(float(r["position_m"]) for r in solved),
                "orientation_rad": distribution(float(r["orientation_rad"]) for r in solved),
            }
    report["trials"] = {}
    for path in sorted(results.rglob("summary.json")):
        summary = json.loads(path.read_text(encoding="utf-8"))
        stream = path.with_name("perception.jsonl")
        if stream.exists():
            frames = [json.loads(row) for row in stream.read_text(encoding="utf-8").splitlines()]
            detected = [r for r in frames if r["status"] == "detected"]
            summary["detected"] = len(detected)
            summary["camera_processing_ms"] = distribution(r["processing_ms"] for r in frames)
            truth = summary["initial_ground_truth"].get("xyz_m")
            if summary["status"] == "camera_probe" and truth:
                summary["localization_m"] = distribution(dist(r["xyz_m"], truth) for r in detected)
            if detected:
                summary["camera_example"] = {
                    name: detected[0][name] for name in
                    ["width", "height", "rgb_encoding", "depth_encoding", "frame", "intrinsics"]
                }
        summary.update(workcell_metrics(path.parent))
        report["trials"][path.parent.relative_to(results).as_posix()] = summary
    return report


def plot(results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    path = results / "numerical" / "benchmark.csv.waypoints.csv"
    if path.exists():
        data = read_csv(path)
        fig, axis = plt.subplots(figsize=(6.5, 4.8), layout="constrained")
        axis.add_patch(plt.Circle((0, 0), .35, color="#d79483", alpha=.45, label="Forbidden set"))
        for name, color in [("baseline", "#20578b"), ("optimized", "#22805e")]:
            rows = [row for row in data if row["path"] == name]
            axis.plot([float(row["joint_1"]) for row in rows],
                      [float(row["joint_2"]) for row in rows], "o-", label=name.title(), color=color)
        axis.set(xlabel="Joint 1 (rad)", ylabel="Joint 2 (rad)", aspect="equal",
                 title="Constrained refinement in the numerical test fixture")
        axis.legend(loc="upper right")
        axis.grid(alpha=.25)
        fig.savefig(results / "numerical" / "path_refinement.png", dpi=160)
        plt.close(fig)

    for path in results.rglob("tracking.csv"):
        rows = read_csv(path)
        if not rows:
            continue
        fig, axes = plt.subplots(3, 2, figsize=(10, 7), sharex=True, layout="constrained")
        stamp = np.array([float(row["stamp_s"]) for row in rows])
        for i, axis in enumerate(axes.flat, start=1):
            axis.plot(stamp - stamp[0], [float(row[f"desired_{i}"]) for row in rows],
                      lw=1.4, label="Controller reference")
            axis.plot(stamp - stamp[0], [float(row[f"actual_{i}"]) for row in rows],
                      lw=.9, ls="--", label="Gazebo feedback")
            axis.set_ylabel(f"Joint {i} (rad)")
            axis.grid(alpha=.25)
        axes[0, 0].legend()
        fig.supxlabel("Simulation time since first feedback (s)")
        fig.savefig(path.with_name("joint_tracking.png"), dpi=150)
        plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path, nargs="?", default=Path("results"))
    parser.add_argument("--plots", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = json.dumps(summarize(args.results), indent=2) + "\n"
    if args.output:
        args.output.write_text(report, encoding="utf-8")
    else:
        print(report, end="")
    if args.plots:
        plot(args.results)


if __name__ == "__main__":
    main()
