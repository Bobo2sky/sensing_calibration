"""Unit tests for tools/validate_imu_frame.py core functions.

Synthetic data only — no bag / ROS2 dependency (per task brief).  The first
three tests are the brief's required tests (verbatim); the rest pin down the
exact semantics chosen for the helpers (inclusive indices, rectangle-rule
integration, no-static sentinel) and the midpoint-to-midpoint windowing of
the /fix yaw cross-check (regression for the fix-round-1 review finding).
"""

import math

import numpy as np

from tools.validate_imu_frame import (
    analyze_segment,
    find_static,
    gravity_tilt,
    integrate_yaw,
)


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


def _synthetic_bag():
    """Synthetic bag dict for ``analyze_segment`` (no ROS2 needed).

    Timeline at 100 Hz IMU / 10 Hz /fix, 1 m/s, math heading 20 deg:

    - t 0-2 s   static (acc = [0, 0, 9.79], gyro = 0)
    - t 2-3 s   pull-away turn: +10 deg of yaw (a heading change that lives
                between the static end and the initial /fix window midpoint)
    - t 3-12 s  straight leg (heading 30 deg)
    - t 12-13 s main turn: +30 deg
    - t 13-20 s straight leg (heading 60 deg)

    Motion samples carry a 2 m/s^2 x-acceleration so they are non-static.
    """
    hz, dur = 100, 20.0
    ts = np.arange(0.0, dur + 1.0 / hz, 1.0 / hz)
    rate_a = math.radians(10.0)  # rad/s over the 1 s pull-away turn
    rate_b = math.radians(30.0)  # rad/s over the 1 s main turn
    gz = np.zeros(ts.size)
    gz[(ts >= 2.0) & (ts < 3.0)] = rate_a
    gz[(ts >= 12.0) & (ts < 13.0)] = rate_b
    gyro = np.zeros((ts.size, 3))
    gyro[:, 2] = gz
    acc = np.tile(np.array([0.0, 0.0, 9.79]), (ts.size, 1))
    acc[ts >= 2.0, 0] = 2.0  # |‖a‖−9.79| = 0.20 > 0.1 -> motion is not static

    # /fix track: integrate the 1 m/s path at 1 kHz, sample at 10 Hz.
    step = 0.001
    tt = np.arange(0.0, dur + step, step)
    th0 = math.radians(20.0)
    heading = np.where(
        tt < 2.0, th0,
        np.where(tt < 3.0, th0 + rate_a * (tt - 2.0),
                 np.where(tt < 12.0, th0 + rate_a,
                          np.where(tt < 13.0, th0 + rate_a + rate_b * (tt - 12.0),
                                   th0 + rate_a + rate_b))))
    east = np.concatenate([[0.0], np.cumsum(np.cos(heading[:-1]))]) * step
    north = np.concatenate([[0.0], np.cumsum(np.sin(heading[:-1]))]) * step
    fix_t = np.linspace(0.0, dur, int(dur * 10) + 1)
    idx = np.rint(fix_t / step).astype(int)
    fix_e, fix_n = east[idx], north[idx]

    radius = 6378137.0
    lat0, lon0 = 31.0, 120.0
    return {
        "imu_t": ts,
        "acc": acc,
        "gyro": gyro,
        "fix_t": fix_t,
        "fix_lat": lat0 + np.degrees(fix_n / radius),
        "fix_lon": lon0 + np.degrees(fix_e / (radius * math.cos(math.radians(lat0)))),
        "fix_status": np.zeros(fix_t.size, dtype=int),
    }


def test_yaw_cross_check_window_is_midpoint_to_midpoint():
    # 回归（fix round 1）：陀螺积分窗口必须与 /fix 弦窗口两端逐中点对齐。
    # 旧实现从静态结束时刻起积分，把起步段（静态结束→初始窗口中点）内
    # 积累的 yaw 误计入一致性差值——本测试在该 bug 下会失败（40° vs 30°）。
    res = analyze_segment(_synthetic_bag())
    yc = res["yaw_check"]
    assert yc is not None
    # 静止段 = 前 2 s；倾角为 0
    assert (res["static"]["start"], res["static"]["end"]) == (0, 199)
    assert abs(res["tilt_deg"]) < 0.05
    # /fix 位移航向变化 = 主转弯 30°（初始/末端窗口都在直线段上）
    assert np.isclose(yc["rotation_deg"], 30.0, atol=0.5)
    # 陀螺积分窗口 [初始窗口中点 ≈4.45 s → 末端窗口中点 19.5 s] 只含主转弯；
    # 若错误地从静态结束（≈2 s）起积分则得 40°（含起步段 10°）
    assert np.isclose(yc["yaw_gyro_deg"], 30.0, atol=0.5)
    assert abs(yc["diff_deg"]) < 0.5
    assert yc["pass"] and res["yaw_pass"] and res["all_pass"]
    # 全段积分仍包含起步段的 10°
    assert np.isclose(res["yaw_full_deg"], 40.0, atol=0.5)
