"""Tests for tools/compare_results.py — cross-algorithm comparison report.

The report consumes Task 11's unified ``results_*.yaml`` records and renders
one markdown row per extrinsic with per-source deltas, the MINS/iKalibr
cross difference, MINS last-window stability (from the MINS ext series files
when co-located) and the distortion residuals / timestamp-convention
declarations (plan Task 12).
"""

from pathlib import Path

import numpy as np
import pytest
import yaml

from tools.calib_io import SE3, load_extrinsics
from tools.compare_results import build_report
from tools.parse_results import unify

CALIB = Path("calib/calibration/sensing")
SEG = "00047"
FRAMES = ("lidar_front", "cam_front_wide", "cam_front_narrow")


def _qrot(q: np.ndarray, deg: float) -> np.ndarray:
    """Rotate quaternion q by deg degrees about x (Hamilton product)."""
    from scipy.spatial.transform import Rotation as Rot

    return (Rot.from_euler("x", deg, degrees=True) * Rot.from_quat(q)).as_quat()


def _make_results(tmp_path: Path, source: str, perturb: dict):
    """Write one unified results yaml: priors + per-frame perturbations."""
    est = {}
    for frame in FRAMES:
        prior = load_extrinsics(CALIB, frame)
        drot, dtr = perturb.get(frame, (0.0, 0.0))
        if drot or dtr:
            t = prior.translation + np.array([dtr / 100.0, 0.0, 0.0])
            est[frame] = SE3(t, _qrot(prior.quat_xyzw, drot))
        else:
            est[frame] = prior
    out = tmp_path / f"results_{source}.yaml"
    unify(SEG, source, est, CALIB, out)
    return out


@pytest.fixture()
def mins_ext_files(tmp_path: Path):
    """A mins dir with a gentle linear drift over the last 5 s (0.02 deg/s
    rot, 0.01 cm/s trans) so the stability column has known values."""
    mins = tmp_path / "mins"
    mins.mkdir()
    prior = load_extrinsics(CALIB, "lidar_front")
    lines = ["# time tx ty tz qx qy qz qw  (MINS ext estimate via /tf)"]
    t0 = 1796980798.0
    for i in range(21):  # 10 s at 2 Hz
        t = t0 + i * 0.5
        drot = 0.0 if i < 10 else 0.02 * (i - 10) * 0.5
        dtr = 0.0 if i < 10 else 0.0001 * (i - 10) * 0.5
        q = _qrot(prior.quat_xyzw, drot)
        p = prior.translation + np.array([dtr, 0.0, 0.0])
        lines.append(
            f"{t:.6f} {p[0]:.9f} {p[1]:.9f} {p[2]:.9f} "
            f"{q[0]:.9f} {q[1]:.9f} {q[2]:.9f} {q[3]:.9f}"
        )
    (mins / "lidar0_ext_est.txt").write_text("\n".join(lines) + "\n")
    return mins


@pytest.fixture()
def distortion_fit(tmp_path: Path):
    fit = {
        "cam_front_wide": {
            "equi4": {"params": [0, 0, 0, 0], "p95_px": 0.283, "max_px": 0.474, "roi80_max_px": 0.287},
        },
        "cam_front_narrow": {
            "brown5": {"params": [0, 0, 0, 0, 0], "p95_px": 0.011, "max_px": 0.168, "roi80_max_px": 0.009},
        },
        "selection": {"cam_front_wide": "equi4", "cam_front_narrow": "brown5"},
    }
    path = tmp_path / "distortion_fit.json"
    import json

    path.write_text(json.dumps(fit, indent=2))
    return path


def test_report_numbers_and_pass(tmp_path, mins_ext_files, distortion_fit):
    """Small deltas (< CAUTION line): exact numbers, no CAUTION marker."""
    mins = _make_results(tmp_path, "mins", {"lidar_front": (0.5, 1.0)})
    ikalibr = _make_results(tmp_path, "ikalibr", {"lidar_front": (0.7, 1.0)})
    out = tmp_path / "report.md"
    md = build_report([mins, ikalibr], out)
    assert out.read_text() == md
    # per-source deltas appear
    assert "0.500" in md and "0.700" in md  # rot deg vs prior
    assert "1.000" in md  # trans cm vs prior
    # cross difference 0.2 deg / 0.0 cm, below the CAUTION line
    assert "0.200" in md
    assert "CAUTION" not in md
    assert "PASS" in md
    # stability column from the ext series: ~0.02 deg/s rot slope
    assert "0.02" in md


def test_report_caution_on_large_cross_diff(tmp_path, mins_ext_files, distortion_fit):
    """Cross difference > 1 deg -> CAUTION line appears; < threshold not."""
    mins = _make_results(tmp_path, "mins", {"lidar_front": (0.1, 1.0)})
    ikalibr = _make_results(tmp_path, "ikalibr", {"lidar_front": (1.5, 1.0)})  # cross 1.4 deg
    md = build_report([mins, ikalibr], tmp_path / "report.md")
    assert "CAUTION" in md
    # CAUTION is only the advisory line; numbers still reported
    assert "1.400" in md

    # below the line (cross 0.9 deg) but above trans line on another run
    mins2 = _make_results(tmp_path, "mins", {"lidar_front": (0.1, 1.0)})
    ikalibr2 = _make_results(tmp_path, "ikalibr", {"lidar_front": (1.0, 1.0)})  # cross 0.9 deg
    md2 = build_report([mins2, ikalibr2], tmp_path / "report2.md")
    assert "CAUTION" not in md2
    assert "0.900" in md2


def test_report_caution_on_large_cross_trans(tmp_path, mins_ext_files, distortion_fit):
    mins = _make_results(tmp_path, "mins", {"lidar_front": (0.0, 2.0)})
    ikalibr = _make_results(tmp_path, "ikalibr", {"lidar_front": (0.0, 8.0)})  # cross 6 cm
    md = build_report([mins, ikalibr], tmp_path / "report.md")
    assert "CAUTION" in md


def test_report_single_source(tmp_path, mins_ext_files, distortion_fit):
    """MINS-only report (iKalibr blocked): rows render, cross column n/a."""
    mins = _make_results(tmp_path, "mins", {"lidar_front": (0.1, 0.2)})
    md = build_report([mins], tmp_path / "report.md")
    assert "lidar_front" in md
    assert "0.100" in md
    assert "N/A" in md  # cross-diff / iKalibr columns


def test_report_embeds_distortion_and_timestamp(tmp_path, mins_ext_files, distortion_fit):
    mins = _make_results(tmp_path, "mins", {})
    md = build_report([mins], tmp_path / "report.md")
    assert "distortion" in md.lower()
    assert "0.283" in md and "0.011" in md  # selected-model p95 residuals
    assert "timestamp_convention: exposure_start" in md


def test_report_embeds_imu_check(tmp_path, mins_ext_files, distortion_fit):
    """The IMU frame check verdict line is embedded when the report exists."""
    (tmp_path / "00047_imu_frame_check.md").write_text(
        "# IMU frame identity check\n\n## Verdict — **PASS**\n"
    )
    mins = _make_results(tmp_path, "mins", {})
    md = build_report([mins], tmp_path / "report.md")
    assert "IMU frame" in md
    assert "PASS" in md
