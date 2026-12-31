"""Plan parity and one private mock ROS 2 → SQLite3 → JSON round trip."""
import hashlib
import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_prefix
import pytest

from grasp_hexapod_diagnostics.plan import build_plan


def run(*args, cwd, name="motion_diag"):
    pkg = "grasp_hexapod_diagnostics"
    exe = Path(get_package_prefix(pkg)) / "lib" / pkg / name
    return subprocess.run([str(exe), *args], cwd=cwd, capture_output=True, text=True, timeout=45)


# Full plans frozen from the reference build_plan at a07d2a6, in option order below.
PLAN_SHA256 = {
    "quick": (
        "c50b3ddf1245609fb84dd970ad7903cd4849931c0e2a3495f090dac657267aa6",
        "d84e370c43c4b0e1ad52682de8d1f47e4c0c156428630b89de77e2d6f1c62a13",
    ),
    "full": (
        "1a9cc3453cfee3d532b70a4968b5d41e6f0c289a905607900ba9499b5c9a0eb3",
        "f71b7f87881eb04c04dcaf1dec45fa3401faaf86c5093ec7930ad83c839f0afe",
    ),
}


@pytest.mark.parametrize("level", ["quick", "full"])
def test_original_plan(level):
    for i, options in enumerate(((level, 0.20, 5., 2.), (level, 0.12, 1.2, 0.7))):
        data = json.dumps(build_plan(*options), sort_keys=True, separators=(",", ":"),
                          ensure_ascii=False, allow_nan=False)
        assert hashlib.sha256(data.encode()).hexdigest() == PLAN_SHA256[level][i], options


def test_default_no_graph_or_record(tmp_path):
    proc = run(cwd=tmp_path)
    assert proc.returncode == 0, proc.stderr
    plans = json.loads(proc.stdout)
    assert set(plans) == {"quick", "full"}
    assert sum(p["dur"] for p in plans["quick"]) == 134.
    assert sum(p["dur"] for p in plans["full"]) == 246.
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize("args", [
    ["--max-speed", "0"], ["--max-speed", "-0.1"], ["--max-speed", "0.21"],
    ["--max-speed", "nan"], ["--rest-time", "inf"], ["--move-time", "0"],
    ["--backend", "serial"], ["--port", "/dev/ttyUSB0"], ["--namespace", "/other"],
    ["--ros-args", "-r", "cmd_vel:=/other"], ["--record-new", "."],
])
def test_invalid_arguments(tmp_path, args):
    result = run(*args, cwd=tmp_path)
    assert result.returncode != 0 and not result.stdout
    assert not list(tmp_path.iterdir())


def test_smoke_roundtrip(tmp_path):
    path = tmp_path / "smoke"
    proc = run("--record-new", str(path), "--level", "smoke", cwd=tmp_path)
    assert proc.returncode == 0, proc.stderr
    info = json.loads(proc.stdout)
    assert info["bag"] == str(path) and info["namespace"].startswith("/hexapod_sim/diag_")
    assert len(info["counts"]) == 14 and min(info["counts"].values()) > 0
    assert (path / "metadata.yaml").is_file()
    proc = run(str(path), "--namespace", info["namespace"], cwd=tmp_path, name="motion_diag_analyze")
    assert proc.returncode == 0, proc.stderr
    report = json.loads(proc.stdout)
    assert len(report["legs"]) == 6 and all(leg["tracking"] for leg in report["legs"].values())
    assert report["cmd_vel"]["max_linear_xy_m_s"] == 0.04
    assert 27. < report["cmd_vel"]["timing"]["rate_hz"] < 31.
    modes = [(seg["mode"], seg["status"]) for seg in report["mode_segments"]]
    assert ("home", "success") in modes and ("walk", "running") in modes
    assert modes[-1] == ("walk", "failed")  # Explicit ABORT after the zero-velocity tail.
    print("recorded", info, "overlap", report["overlap_s"], "Hz", report["cmd_vel"]["timing"]["rate_hz"])
