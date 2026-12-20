import json
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).with_name("franka_conveyor_pick_place_v8.py")


# runs the simulation headless and loads its JSON QA report
def run_sim(tmp_path, *extra_args):
    report_file = tmp_path / "report.json"
    cmd = [sys.executable, str(SCRIPT), "--headless", "--report-json", str(report_file), *extra_args]
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
    print(res.stdout[-2000:])
    data = json.loads(report_file.read_text()) if report_file.exists() else None
    return res, data


# baseline 3-cube run into the collection bin
def test_nominal_three_cubes(tmp_path):
    res, data = run_sim(tmp_path, "--cubes", "3", "--trials", "1")
    assert res.returncode == 0
    assert data is not None
    t = data["trials"][0]
    assert t["passed"] is True
    assert t["arrived"] == 3
    assert t["fault_reason"] is None


# verifies dynamic entry-zone spawning for more cubes than fit at once
def test_dynamic_spawning_six_cubes(tmp_path):
    res, data = run_sim(tmp_path, "--cubes", "6", "--trials", "1")
    assert res.returncode == 0
    assert data is not None
    t = data["trials"][0]
    assert t["passed"] is True
    assert t["arrived"] == 6
    assert t["fault_reason"] is None


# checks multiple belt speeds with two-stage slowdown active
@pytest.mark.parametrize("speed", [0.05, 0.10, 0.20])
def test_belt_speeds(tmp_path, speed):
    res, data = run_sim(tmp_path, "--cubes", "2", "--trials", "1", "--belt-speed", str(speed))
    assert res.returncode == 0
    assert data is not None
    assert data["trials"][0]["arrived"] == 2


# 1 injected miss should be caught mid-cycle, retried, and still pass
def test_recoverable_miss_retries(tmp_path):
    res, data = run_sim(tmp_path, "--cubes", "1", "--trials", "1", "--inject-miss", "1", "--max-retries", "2")
    assert res.returncode == 0
    assert data is not None
    t = data["trials"][0]
    assert t["passed"] is True
    assert t["retries"] >= 1
    assert t["empty_grasps"] >= 1
    assert t["fault_reason"] is None


# exhausting retries should halt safely and report a fault
def test_unrecoverable_miss_fault(tmp_path):
    _, data = run_sim(tmp_path, "--cubes", "1", "--trials", "1", "--inject-miss", "3", "--max-retries", "2")
    assert data is not None
    assert data["passed_trials"] == 0
    t = data["trials"][0]
    assert t["passed"] is False
    assert t["fault_reason"] is not None
    assert "exceeded max_retries=2" in t["fault_reason"]


# bypassing slowdown at high speed should trigger the stopper-zone overshoot fault
def test_overshoot_fault(tmp_path):
    _, data = run_sim(tmp_path, "--cubes", "1", "--trials", "1", "--belt-speed", "1.5", "--disable-slowdown")
    assert data is not None
    assert data["passed_trials"] == 0
    t = data["trials"][0]
    assert t["passed"] is False
    assert t["fault_reason"] is not None
    assert "overshoot_fault" in t["fault_reason"]
