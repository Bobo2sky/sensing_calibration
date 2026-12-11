from pathlib import Path

import numpy as np

from tools.calib_io import load_extrinsics, load_intrinsics, fit_distortion

CALIB = Path("calib/calibration/sensing")

def test_load_extrinsics_front_lidar():
    se3 = load_extrinsics(CALIB, "lidar_front")
    assert np.allclose(se3.translation, [1.815003424263, 0.033877418034, 1.284483423976])
    assert np.allclose(se3.quat_xyzw, [0.006142669694940524, 0.038384201456463554,
                                       0.014008926192824577, 0.9991459706541844])
    T = se3.to_matrix4()
    assert T.shape == (4, 4) and np.allclose(T @ se3.inv().to_matrix4(), np.eye(4))

def test_load_intrinsics_front_wide():
    intr = load_intrinsics(CALIB, "cam_front_wide")
    assert np.isclose(intr.fx, 1187.2850070342) and len(intr.d) == 8

def test_fit_front_narrow_brown5():
    intr = load_intrinsics(CALIB, "cam_front_narrow")
    r = fit_distortion(intr, "brown5")
    assert r.max_px < 0.2          # 实测基准

def test_fit_front_wide_radtan4_unusable():
    r = fit_distortion(load_intrinsics(CALIB, "cam_front_wide"), "radtan4")
    assert r.max_px > 5            # 实测 10.6px → 必须判不可用

def test_fit_front_wide_brown5_central_roi_ok():
    r = fit_distortion(load_intrinsics(CALIB, "cam_front_wide"), "brown5")
    assert r.roi80_max_px < 0.25 and r.p95_px < 0.3
