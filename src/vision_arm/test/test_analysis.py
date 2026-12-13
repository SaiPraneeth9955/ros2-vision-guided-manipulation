from pathlib import Path
import runpy

import pytest


ANALYSIS = runpy.run_path(str(Path(__file__).resolve().parents[3] / "tools" / "analyze.py"))


def test_distribution_handles_sparse_inputs():
    distribution = ANALYSIS["distribution"]
    assert distribution([]) == {}
    assert distribution([4, 2]) == {"n": 2, "median": 3, "max": 4}
    assert distribution(range(20))["p95"] == pytest.approx(18.05)


def test_workcell_aggregation_retains_rejected_plans(tmp_path):
    (tmp_path / "metrics.csv").write_text(
        "planning,approach,20.0,1\n"
        "planning,carry,23.0,-1\n"
        "tracking,approach,1200.0,20,0.002,0.003,0.001\n",
        encoding="utf-8",
    )
    (tmp_path / "joints.csv").write_text(
        "stamp_s,joint,position,velocity\n1.01,joint_1,0,0\n1.02,joint_1,0,0\n",
        encoding="utf-8",
    )
    report = ANALYSIS["workcell_metrics"](tmp_path)
    assert report["planning_attempts"] == 2
    assert report["planning_successes"] == 1
    assert report["planning_wall_ms"]["median"] == pytest.approx(21.5)
    assert report["max_tracking_rmse_rad"] == pytest.approx(.002)
    assert report["joint_feedback_period_sim_s"]["median"] == pytest.approx(.01)
