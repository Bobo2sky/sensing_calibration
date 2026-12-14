"""Tests for tools/parse_results.py — unified result parsing (plan Task 11).

Fixtures:
* ``mins_ext_est.txt`` mirrors the real MINS subscribe-mode capture format
  (``time tx ty tz qx qy qz qw``, no sigma columns — the /tf recorder has no
  uncertainty; the plan's ``+ 7 sigma columns`` assumption does not hold for
  this capture mode, so ``MinsExtSeries.sigmas`` is None).
* ``ikalibr_param.yaml`` is a SYNTHETIC minimal CalibParam YAML.  No real
  iKalibr solve output exists — the Task 7 smoke was blocked by the segment's
  weak excitation (rotation-init gate), so the fixture was hand-built from
  the exact cereal YAML layout the solver writes (verified empirically by
  serializing a CalibParamManager through the ported library: maps are lists
  of ``{key, value}`` items, SO3d as ``qx/qy/qz/qw``, Vector3d as
  ``r0c0/r1c0/r2c0``, root ``CalibParam`` -> ``EXTRI/TEMPORAL/INTRI/GRAVITY``).

Convention resolution (the "prior round-trip" mandated by the task brief):
* MINS ext rows are bit-identical to the EOL priors in the first sample, so
  the est direction is the same ``T_base_link_sensor`` the EOL extrinsics
  YAML stores — NO JPL inversion, NO quaternion reorder.  The round-trip test
  below pins this: parse a fixture row built from the real first sample and
  require equality with ``load_extrinsics``.
* iKalibr ``SO3_CmToBr``/``POS_CmInBr`` ("Cm in Br") is T_reference_sensor;
  with the PoC's IMU==base_link identity, Br == base_link, so it is also the
  same direction as the EOL prior (no inversion).  Pinned by the synthetic
  fixture built FROM the priors.
"""

from pathlib import Path

import numpy as np
import pytest
import yaml

from tools.calib_io import SE3, load_extrinsics
from tools.parse_results import (
    MINS_FILES,
    TOPIC_TO_FRAME,
    parse_ikalibr,
    parse_mins_ext,
    unify,
)

CALIB = Path("calib/calibration/sensing")
FIX = Path("tests/fixtures")
SEG = "00047"


# ---------------------------------------------------------------- parse_mins_ext

def test_parse_mins_ext_rows():
    """3 known rows parse back exactly; sigmas is None (no sigma columns)."""
    series = parse_mins_ext(FIX / "mins_ext_est.txt")
    assert series.times.shape == (3,)
    assert series.quats_xyzw.shape == (3, 4)
    assert series.trans.shape == (3, 3)
    assert series.sigmas is None
    assert series.times[0] == pytest.approx(1796980798.165851831)
    # row0 = the real first sample of outputs/00047/mins/cam0_ext_est.txt
    assert series.trans[0] == pytest.approx([1.954994463, 0.064922307, 1.094626353])
    assert series.quats_xyzw[0] == pytest.approx(
        [-0.494865587, 0.489782667, -0.505230878, 0.509865423]
    )
    # the last row is the perturbed final estimate
    assert series.quats_xyzw[-1][3] == pytest.approx(0.5099, abs=1e-3)


def test_parse_mins_ext_round_trip_prior():
    """Convention test: a prior-valued row parses back to the EOL prior SE3."""
    series = parse_mins_ext(FIX / "mins_ext_est.txt")
    est = SE3(translation=series.trans[0], quat_xyzw=series.quats_xyzw[0])
    prior = load_extrinsics(CALIB, "cam_front_wide")
    assert est.translation == pytest.approx(prior.translation, abs=1e-9)
    assert est.quat_xyzw == pytest.approx(prior.quat_xyzw, abs=1e-9)


# ---------------------------------------------------------------- parse_ikalibr

def test_parse_ikalibr_known_values():
    """The synthetic fixture (built from the EOL priors) parses back to them."""
    est = parse_ikalibr(FIX / "ikalibr_param.yaml")
    assert set(est) == {"cam_front_wide", "cam_front_narrow", "lidar_front"}
    for frame, se in est.items():
        prior = load_extrinsics(CALIB, frame)
        assert se.translation == pytest.approx(prior.translation, abs=1e-12)
        assert se.quat_xyzw == pytest.approx(prior.quat_xyzw, abs=1e-12)


def test_topic_to_frame_covers_poc_sensors():
    assert TOPIC_TO_FRAME["/sensing/camera/front_wide/image_compressed"] == "cam_front_wide"
    assert TOPIC_TO_FRAME["/sensing/camera/front_narrow/image_compressed"] == "cam_front_narrow"
    assert TOPIC_TO_FRAME["/sensing/lidar/front/pointcloud_raw"] == "lidar_front"
    # MINS file name -> frame mapping used by the CLI
    assert MINS_FILES == {
        "cam0": "cam_front_wide",
        "cam1": "cam_front_narrow",
        "lidar0": "lidar_front",
    }


# ---------------------------------------------------------------------- unify

def _unify_records(est: dict, tmp_path: Path):
    return unify(SEG, "mins", est, CALIB, tmp_path / "results_mins.yaml")


def test_unify_schema_complete(tmp_path):
    records = _unify_records(
        {f: load_extrinsics(CALIB, f) for f in ("lidar_front", "cam_front_wide", "cam_front_narrow")},
        tmp_path,
    )
    assert len(records) == 3
    for rec in records:
        assert set(rec) == {
            "parent_frame", "child_frame", "transform", "source",
            "sigma", "delta_vs_eol_prior", "segment",
        }
        assert rec["parent_frame"] == "base_link"
        assert rec["child_frame"] in ("lidar_front", "cam_front_wide", "cam_front_narrow")
        assert rec["source"] == "mins"
        assert rec["sigma"] is None
        assert rec["segment"] == SEG
        tf = rec["transform"]
        assert set(tf) == {"translation", "rotation_quaternion"}
        assert set(tf["translation"]) == {"x", "y", "z"}
        assert set(tf["rotation_quaternion"]) == {"x", "y", "z", "w"}
        assert set(rec["delta_vs_eol_prior"]) == {"rot_deg", "trans_cm"}


def test_unify_prior_round_trip_zero_delta(tmp_path):
    """Priors in -> delta_vs_eol_prior zero (rot to 1e-4 deg: EOL quats are
    slightly off unit norm, so the normalized rot-matrices differ in the 6th
    digit), translation exactly zero."""
    est = {f: load_extrinsics(CALIB, f) for f in ("lidar_front", "cam_front_wide", "cam_front_narrow")}
    records = _unify_records(est, tmp_path)
    for rec in records:
        assert rec["delta_vs_eol_prior"]["rot_deg"] == pytest.approx(0.0, abs=1e-4)
        assert rec["delta_vs_eol_prior"]["trans_cm"] == pytest.approx(0.0, abs=1e-9)


def test_unify_delta_magnitude(tmp_path):
    """A 2 cm / 2 deg perturbation reports as ~2 cm / ~2 deg."""
    from scipy.spatial.transform import Rotation as Rot

    prior = load_extrinsics(CALIB, "lidar_front")
    # 2 deg rotation about x applied on the left: R2 = R_dx (x) R_prior
    q2 = (Rot.from_euler("x", 2.0, degrees=True) * Rot.from_quat(prior.quat_xyzw)).as_quat()
    t2 = prior.translation + np.array([0.02, 0.0, 0.0])
    records = unify(
        SEG, "ikalibr", {"lidar_front": SE3(t2, q2)}, CALIB, tmp_path / "results_ikalibr.yaml"
    )
    rec = records[0]
    assert rec["source"] == "ikalibr"
    assert rec["delta_vs_eol_prior"]["rot_deg"] == pytest.approx(2.0, abs=0.05)
    assert rec["delta_vs_eol_prior"]["trans_cm"] == pytest.approx(2.0, abs=1e-6)


def test_unify_writes_yaml(tmp_path):
    out = tmp_path / "results_mins.yaml"
    est = {"lidar_front": load_extrinsics(CALIB, "lidar_front")}
    records = unify(SEG, "mins", est, CALIB, out)
    data = yaml.safe_load(out.read_text())
    assert data == records
