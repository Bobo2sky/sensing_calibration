"""Unit tests for tools/validate_imu_frame.py core functions.

Synthetic data only — no bag / ROS2 dependency (per task brief).  The first
three tests are the brief's required tests (verbatim); the rest pin down the
exact semantics chosen for the helpers (inclusive indices, rectangle-rule
integration, no-static sentinel).
"""

import numpy as np

from tools.validate_imu_frame import find_static, gravity_tilt, integrate_yaw


def test_find_static_detects_static_prefix():
    # 200 帧 g=[0,0,9.79] 静态 + 100 帧含机动
    gyro_mag = np.concatenate([np.zeros(200), np.full(100, 0.5)])
    start, end = find_static(np.full(300, 9.79), gyro_mag)
    assert start == 0 and end >= 199


def test_gravity_tilt_zero_for_upright():
    assert abs(gravity_tilt(np.array([0.0, 0.0, 9.79]))) < 1e-9


def test_integrate_yaw_constant_rate():
    assert np.isclose(integrate_yaw(np.array([0.1]), np.array([0.0, 1.0])), 0.1)


def test_find_static_longest_run_wins():
    # 短静态段 + 机动 + 更长静态段：返回最长连续段（闭区间索引）
    acc = np.concatenate([np.full(50, 9.79), np.full(100, 3.0), np.full(200, 9.79)])
    gyro = np.concatenate([np.zeros(50), np.full(100, 0.4), np.zeros(200)])
    start, end = find_static(acc, gyro)
    assert (start, end) == (150, 349)


def test_find_static_none_returns_sentinel():
    start, end = find_static(np.full(10, 9.0), np.zeros(10))
    assert (start, end) == (-1, -1)


def test_find_static_g_override():
    acc = np.full(10, 9.95)
    assert find_static(acc, np.zeros(10)) == (-1, -1)
    assert find_static(acc, np.zeros(10), g=9.95) == (0, 9)


def test_gravity_tilt_known_angle():
    v = np.array([np.sin(0.1), 0.0, np.cos(0.1)]) * 9.79
    assert np.isclose(gravity_tilt(v), np.degrees(0.1))


def test_integrate_yaw_rectangle_over_samples():
    # 等长样本序列：gyro_z[i] 保持在区间 (ts[i], ts[i+1]) 上，末样本无后续区间不参与
    ts = np.array([0.0, 1.0, 2.0, 3.0])
    gz = np.array([0.1, 0.2, 0.3, 9.9])
    assert np.isclose(integrate_yaw(gz, ts), 0.1 + 0.2 + 0.3)


def test_integrate_yaw_empty():
    assert integrate_yaw(np.array([]), np.array([0.0, 1.0])) == 0.0
    assert integrate_yaw(np.array([0.1]), np.array([0.5])) == 0.0
