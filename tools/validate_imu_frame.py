"""IMU frame identity validation for the G150 offline calibration PoC.

Before the IMU is trusted as the reference sensor for LiDAR/camera
extrinsic estimation, this tool checks that its frame is the expected
"upright" vehicle IMU frame (z up, yaw about z) on a recorded segment:

1. **Gravity tilt** — the mean specific force over the longest static
   window must point along the frame +z axis (tilt < 1 deg).  A flipped
   (z-down) or strongly tilted mount fails here.
2. **Yaw consistency** — the gyro-integrated yaw change must agree with
   the heading change implied by the GNSS ``/fix`` displacement
   direction within +/-5 deg (coarse check: ``/fix`` is plain GNSS, not
   RTK).  A yaw axis that is not the vertical, a wrong gyro scale or a
   swapped axis fails here.

Bag reading uses ``rosbag2_py`` (ROS2 Humble, mcap storage) and therefore
requires ``source /opt/ros/humble/setup.bash`` first.  The three core
functions (:func:`find_static`, :func:`gravity_tilt`, :func:`integrate_yaw`)
are pure numpy and are unit-tested without ROS2.

Units in this bag (verified): angular velocity rad/s, linear
acceleration m/s^2, gravity magnitude ~9.79 m/s^2.

Usage::

    python3 tools/validate_imu_frame.py data/hg_data_00047_*.mcap -o reports/

writes ``<seg>_imu_frame_check.md`` (default output dir ``reports/``,
created if missing) and exits 0 only when both checks pass.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np

__all__ = ["find_static", "gravity_tilt", "integrate_yaw", "main"]

# Static-detection thresholds (per PoC brief).
ACC_TOL = 0.1        # m/s^2, | ||a|| - g | < ACC_TOL
GYRO_TOL = 0.01      # rad/s, ||omega|| < GYRO_TOL
DEFAULT_G = 9.79     # m/s^2, measured gravity magnitude in this bag

# Pass lines.
TILT_PASS_DEG = 1.0          # gravity tilt pass line (< 1 deg)
YAW_TOL_DEG = 5.0            # yaw consistency vs /fix displacement heading

# Bag topics.
IMU_TOPIC = "/imu/data"
FIX_TOPIC = "/fix"

# /fix displacement windows for the yaw cross-check (seconds).
FIX_INIT_LEAD_S = 1.0    # skip right after static end (creep, fix jitter)
FIX_INIT_SPAN_S = 3.0     # initial displacement window (straight pull-away)
FIX_FINAL_SPAN_S = 1.0    # final displacement window (last second of /fix)
FIX_MIN_DISP_M = 0.5      # min displacement for a usable heading

# Local ENU conversion.
EARTH_R_M = 6378137.0


# ----------------------------------------------------------------------------
# Core functions (pure numpy; unit-tested without ROS2)
# ----------------------------------------------------------------------------

def find_static(acc_mag, gyro_mag, g: float = DEFAULT_G) -> Tuple[int, int]:
    """Longest contiguous static run, inclusive index range ``(start, end)``.

    A sample is static iff ``abs(|acc_mag| - g) < 0.1`` (m/s^2) and
    ``gyro_mag < 0.01`` (rad/s).  ``acc_mag``/``gyro_mag`` are per-sample
    norms of the acceleration / angular-velocity vectors.

    Returns ``(-1, -1)`` when no sample qualifies.  Indices are inclusive,
    i.e. the static segment is ``acc_mag[start:end + 1]``.
    """
    acc_mag = np.asarray(acc_mag, dtype=float)
    gyro_mag = np.asarray(gyro_mag, dtype=float)
    if acc_mag.ndim != 1 or gyro_mag.ndim != 1:
        raise ValueError("acc_mag and gyro_mag must be 1-D")
    if acc_mag.shape != gyro_mag.shape:
        raise ValueError(
            f"shape mismatch: acc_mag {acc_mag.shape} vs gyro_mag {gyro_mag.shape}"
        )
    ok = (np.abs(acc_mag - g) < ACC_TOL) & (gyro_mag < GYRO_TOL)
    best_start, best_len = -1, 0
    cur_start, cur_len = -1, 0
    for i, good in enumerate(ok):
        if good:
            if cur_len == 0:
                cur_start = i
            cur_len += 1
            if cur_len > best_len:
                best_start, best_len = cur_start, cur_len
        else:
            cur_len = 0
    if best_len == 0:
        return -1, -1
    return int(best_start), int(best_start + best_len - 1)


def gravity_tilt(acc_mean) -> float:
    """Tilt of the mean static specific-force vector off the frame +z axis.

    ``acc_mean`` is the (3,) mean acceleration vector over the static
    segment (m/s^2); gravity is expected along +z.  Returns the tilt in
    degrees — ``atan2(hypot(ax, ay), az)`` — so [0, 0, 9.79] maps to 0 deg
    and an upside-down mount maps to ~180 deg.  A zero vector returns 0.0.
    """
    v = np.asarray(acc_mean, dtype=float).reshape(-1)
    if v.size != 3:
        raise ValueError(f"acc_mean must have 3 elements, got shape {np.shape(acc_mean)}")
    if not np.any(v):
        return 0.0
    return float(np.degrees(np.arctan2(float(np.hypot(v[0], v[1])), float(v[2]))))


def integrate_yaw(gyro_z, ts) -> float:
    """Rectangle-rule integral of yaw rate over timestamps.

    ``gyro_z[i]`` is the rate held constant over the interval
    ``(ts[i], ts[i+1])``; when ``len(gyro_z) == len(ts)`` the last rate has
    no following interval and is unused.  Returns the raw integral
    (radians for rad/s inputs and second timestamps); callers convert to
    degrees.  Fewer than two timestamps or an empty rate array yields 0.0.
    """
    rates = np.asarray(gyro_z, dtype=float)
    ts = np.asarray(ts, dtype=float)
    if rates.ndim != 1 or ts.ndim != 1:
        raise ValueError("gyro_z and ts must be 1-D")
    if ts.size < 2 or rates.size == 0:
        return 0.0
    n = min(rates.size, ts.size - 1)
    dt = np.diff(ts)[:n]
    return float(np.dot(rates[:n], dt))


# ----------------------------------------------------------------------------
# Bag reading (rosbag2_py — requires ROS2 Humble environment)
# ----------------------------------------------------------------------------

def read_bag(mcap_path: Path) -> Dict[str, np.ndarray]:
    """Read ``/imu/data`` and ``/fix`` from an mcap bag via rosbag2_py.

    Imports ROS2 bindings lazily so this module stays importable without a
    ROS2 environment (the core functions are pure numpy).  Timestamps use
    the message header stamp when it is non-zero, else the receive time.
    """
    import rosbag2_py  # noqa: WPS433 (deliberately lazy)
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage_id = "mcap" if mcap_path.suffix.lower() == ".mcap" else ""
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(mcap_path), storage_id=storage_id),
        rosbag2_py.ConverterOptions(
            input_serialization_format="cdr", output_serialization_format="cdr"
        ),
    )
    types = {tt.name: tt.type for tt in reader.get_all_topics_and_types()}
    if IMU_TOPIC not in types:
        raise RuntimeError(f"{IMU_TOPIC} not present in {mcap_path}")
    imu_cls = get_message(types[IMU_TOPIC])
    fix_cls = get_message(types[FIX_TOPIC]) if FIX_TOPIC in types else None

    imu_t, acc, gyro = [], [], []
    fix_t, fix_lat, fix_lon, fix_status = [], [], [], []

    def _stamp(msg, recv_ns: int) -> float:
        s = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        return s if s > 0.0 else recv_ns * 1e-9

    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == IMU_TOPIC:
            m = deserialize_message(data, imu_cls)
            imu_t.append(_stamp(m, t_ns))
            acc.append(
                (m.linear_acceleration.x, m.linear_acceleration.y,
                 m.linear_acceleration.z)
            )
            gyro.append(
                (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z)
            )
        elif topic == FIX_TOPIC and fix_cls is not None:
            m = deserialize_message(data, fix_cls)
            fix_t.append(_stamp(m, t_ns))
            fix_lat.append(m.latitude)
            fix_lon.append(m.longitude)
            fix_status.append(int(m.status.status))

    if not imu_t:
        raise RuntimeError(f"no {IMU_TOPIC} messages in {mcap_path}")
    return {
        "imu_t": np.asarray(imu_t, dtype=float),
        "acc": np.asarray(acc, dtype=float),
        "gyro": np.asarray(gyro, dtype=float),
        "fix_t": np.asarray(fix_t, dtype=float),
        "fix_lat": np.asarray(fix_lat, dtype=float),
        "fix_lon": np.asarray(fix_lon, dtype=float),
        "fix_status": np.asarray(fix_status, dtype=int),
    }


# ----------------------------------------------------------------------------
# Segment analysis
# ----------------------------------------------------------------------------

def _wrap_deg(angle_deg: float) -> float:
    """Wrap degrees into (-180, 180]."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def _fix_displacement(fix_t: np.ndarray, east: np.ndarray, north: np.ndarray,
                      t0: float, t1: float) -> Optional[Dict[str, float]]:
    """Displacement vector of the /fix chord over [t0, t1] (ENU, meters).

    Returns None when fewer than two fixes fall in the window or the
    displacement is below ``FIX_MIN_DISP_M``.
    """
    i0 = int(np.searchsorted(fix_t, t0, side="left"))
    i1 = int(np.searchsorted(fix_t, t1, side="right")) - 1
    if i0 >= fix_t.size or i1 <= i0:
        return None
    d_e = float(east[i1] - east[i0])
    d_n = float(north[i1] - north[i0])
    dist = math.hypot(d_e, d_n)
    if dist < FIX_MIN_DISP_M:
        return None
    return {
        "t0": float(fix_t[i0]),
        "t1": float(fix_t[i1]),
        "d_e": d_e,
        "d_n": d_n,
        "dist_m": dist,
        # compass heading of the displacement (0=N, 90=E, clockwise)
        "heading_deg": math.degrees(math.atan2(d_e, d_n)) % 360.0,
        # math angle of the displacement (0=E, counterclockwise positive)
        "angle_deg": math.degrees(math.atan2(d_n, d_e)),
    }


def analyze_segment(bag: Dict[str, np.ndarray],
                    g: float = DEFAULT_G) -> Dict[str, object]:
    """Run the IMU frame checks on one bag's data; returns report fields."""
    ts = bag["imu_t"]
    acc = bag["acc"]
    gyro = bag["gyro"]
    t0 = float(ts[0])

    acc_mag = np.linalg.norm(acc, axis=1)
    gyro_mag = np.linalg.norm(gyro, axis=1)
    start, end = find_static(acc_mag, gyro_mag, g)
    has_static = start >= 0
    if has_static:
        acc_mean = acc[start:end + 1].mean(axis=0)
        tilt_deg = gravity_tilt(acc_mean)
        static = {
            "start": start,
            "end": end,
            "n": end - start + 1,
            "t0": float(ts[start]) - t0,
            "t1": float(ts[end]) - t0,
            "acc_mean": acc_mean,
            "acc_mean_norm": float(np.linalg.norm(acc_mean)),
        }
    else:
        acc_mean = np.zeros(3)
        tilt_deg = float("nan")
        static = None
    tilt_pass = has_static and tilt_deg < TILT_PASS_DEG

    gz = gyro[:, 2]
    yaw_full_deg = math.degrees(integrate_yaw(gz, ts))

    # --- yaw consistency vs /fix displacement heading (coarse) ----------
    yaw_check: Optional[Dict[str, object]] = None
    fix_t = bag["fix_t"]
    if fix_t.size >= 2:
        lat = bag["fix_lat"]
        lon = bag["fix_lon"]
        lat0 = float(lat[0])
        east = np.radians(lon - lon[0]) * EARTH_R_M * math.cos(math.radians(lat0))
        north = np.radians(lat - lat0) * EARTH_R_M
        # motion starts when the static window ends
        t_motion0 = float(ts[end]) if has_static else float(ts[0])
        init = _fix_displacement(
            fix_t, east, north,
            t_motion0 + FIX_INIT_LEAD_S,
            t_motion0 + FIX_INIT_LEAD_S + FIX_INIT_SPAN_S,
        )
        final = _fix_displacement(
            fix_t, east, north,
            float(fix_t[-1]) - FIX_FINAL_SPAN_S,
            float(fix_t[-1]),
        )
        if init is not None and final is not None:
            # heading change seen by /fix (counterclockwise positive,
            # matching a positive gyro_z rotation about the up axis)
            rotation_deg = _wrap_deg(final["angle_deg"] - init["angle_deg"])
            # gyro yaw over the matched interval: midpoint of the initial
            # displacement window -> midpoint of the final displacement
            # window.  Each /fix chord approximates the mean heading over
            # its window (i.e. the heading at mid-window), so both ends are
            # matched midpoint-to-midpoint; yaw accrued between the static
            # end and the initial window midpoint is deliberately excluded
            # from the comparison (it is not visible to the /fix chords).
            t_mid_init = 0.5 * (init["t0"] + init["t1"])
            t_mid_final = 0.5 * (final["t0"] + final["t1"])
            m = (ts >= t_mid_init) & (ts <= t_mid_final)
            yaw_gyro_deg = math.degrees(integrate_yaw(gz[m], ts[m]))
            diff_deg = _wrap_deg(yaw_gyro_deg - rotation_deg)
            yaw_check = {
                "init": init,
                "final": final,
                "rotation_deg": rotation_deg,
                "t_check_start": t_mid_init - t0,
                "t_check_end": t_mid_final - t0,
                "yaw_gyro_deg": yaw_gyro_deg,
                "diff_deg": diff_deg,
                "pass": abs(diff_deg) <= YAW_TOL_DEG,
            }
    yaw_pass = bool(yaw_check["pass"]) if yaw_check is not None else False
    yaw_na = yaw_check is None

    return {
        "t0": t0,
        "n_imu": int(ts.size),
        "dur_s": float(ts[-1] - ts[0]),
        "rate_hz": (ts.size - 1) / float(ts[-1] - ts[0]) if ts.size > 1 else 0.0,
        "n_fix": int(fix_t.size),
        "fix_status": sorted(set(int(s) for s in bag["fix_status"])),
        "g": g,
        "static": static,
        "tilt_deg": tilt_deg,
        "tilt_pass": tilt_pass,
        "yaw_full_deg": yaw_full_deg,
        "yaw_check": yaw_check,
        "yaw_pass": yaw_pass,
        "yaw_na": yaw_na,
        "all_pass": bool(tilt_pass and yaw_pass and not yaw_na),
    }


# ----------------------------------------------------------------------------
# Report + CLI
# ----------------------------------------------------------------------------

def segment_name(mcap: Path) -> str:
    """Segment id from a bag filename like hg_data_00047_<vin>_<date>.mcap."""
    stem = mcap.stem
    if stem.startswith("hg_data_"):
        rest = stem[len("hg_data_"):]
        return rest.split("_", 1)[0] if rest else stem
    return stem


def _fmt(v: float, nd: int = 2) -> str:
    return f"{v:.{nd}f}"


def build_report(seg: str, mcap: Path, res: Dict[str, object]) -> str:
    """Markdown report for one segment (includes the /fix non-RTK caveat)."""
    lines = []
    a = lines.append
    a(f"# IMU frame identity check — segment `{seg}`")
    a("")
    a(f"- **Bag**: `{mcap}`")
    a(f"- **IMU**: `{IMU_TOPIC}` — {res['n_imu']} msgs, "
      f"{_fmt(res['dur_s'])} s @ {_fmt(res['rate_hz'], 1)} Hz; "
      f"units rad/s (gyro), m/s² (acc)")
    a(f"- **GNSS**: `{FIX_TOPIC}` — {res['n_fix']} msgs, "
      f"NavSatFix status = {res['fix_status']} (plain GNSS, not RTK)")
    a(f"- **Reference gravity**: g = {_fmt(res['g'])} m/s²")
    a("")

    # --- static segment ------------------------------------------------
    a("## 1. Static segment (`find_static`)")
    a("")
    static = res["static"]
    if static is not None:
        am = static["acc_mean"]
        a(f"- longest run with |‖a‖−g| < {ACC_TOL} m/s² and ‖ω‖ < {GYRO_TOL} rad/s: "
          f"samples **[{static['start']}, {static['end']}]** "
          f"({static['n']} frames, t = {_fmt(static['t0'])}–{_fmt(static['t1'])} s)")
        a(f"- mean specific force over static: "
          f"({_fmt(am[0], 3)}, {_fmt(am[1], 3)}, {_fmt(am[2], 3)}) m/s², "
          f"‖ā‖ = {_fmt(static['acc_mean_norm'], 3)} m/s²")
    else:
        a(f"- **no contiguous window satisfies |‖a‖−g| < {ACC_TOL} and "
          f"‖ω‖ < {GYRO_TOL}** — gravity tilt cannot be evaluated")
    a("")

    # --- gravity tilt --------------------------------------------------
    verdict = "PASS" if res["tilt_pass"] else ("N/A" if static is None else "FAIL")
    a(f"## 2. Gravity tilt (frame z-axis vs gravity) — **{verdict}**")
    a("")
    if static is not None:
        a(f"- tilt = **{_fmt(res['tilt_deg'])}°** (pass line < {TILT_PASS_DEG}°)")
        a(f"- z-axis aligned with gravity: "
          f"{'yes' if res['tilt_pass'] else 'NO — frame is tilted or flipped'}")
    else:
        a("- tilt not computable (no static segment)")
    a("")

    # --- gyro yaw -----------------------------------------------------
    a("## 3. Gyro-integrated yaw (`integrate_yaw`)")
    a("")
    a(f"- full segment (t = 0 → {_fmt(res['dur_s'])} s): "
      f"**{_fmt(res['yaw_full_deg'])}°**")
    yc = res["yaw_check"]
    if yc is not None:
        a(f"- cross-check window (t = {_fmt(yc['t_check_start'])} → "
          f"{_fmt(yc['t_check_end'])} s): **{_fmt(yc['yaw_gyro_deg'])}°**")
    a("")

    # --- yaw consistency vs /fix --------------------------------------
    if yc is not None:
        verdict = "PASS" if yc["pass"] else "FAIL"
        a(f"## 4. Yaw consistency vs /fix displacement heading "
          f"(±{YAW_TOL_DEG:.0f}°) — **{verdict}**")
        a("")
        a("> ⚠️ **/fix is NOT RTK** (NavSatFix status = STATUS_FIX, "
          "position_covariance_type = UNKNOWN; typical accuracy ~13 m σ). "
          "This is a **coarse** cross-check of yaw consistency only — it is "
          "not an extrinsic ground truth.")
        a("")
        init = yc["init"]
        final = yc["final"]
        bag_t0 = float(res["t0"])
        a(f"- initial displacement window (straight pull-away) "
          f"[{_fmt(init['t0'] - bag_t0)}, {_fmt(init['t1'] - bag_t0)}] s: "
          f"{_fmt(init['dist_m'])} m, displacement heading "
          f"{_fmt(init['heading_deg'], 1)}°")
        a(f"- final displacement window "
          f"[{_fmt(final['t0'] - bag_t0)}, {_fmt(final['t1'] - bag_t0)}] s: "
          f"{_fmt(final['dist_m'])} m, displacement heading "
          f"{_fmt(final['heading_deg'], 1)}°")
        a(f"- /fix displacement heading change: **{_fmt(yc['rotation_deg'])}°** "
          f"({'CCW/left' if yc['rotation_deg'] > 0 else 'CW/right'})")
        a(f"- gyro-integrated yaw over the matched interval "
          f"[{_fmt(yc['t_check_start'])} → {_fmt(yc['t_check_end'])}] s: "
          f"**{_fmt(yc['yaw_gyro_deg'])}°**")
        a(f"- **difference = {_fmt(yc['diff_deg'])}° "
          f"({'≤' if yc['pass'] else '>'} ±{YAW_TOL_DEG:.0f}°) → {verdict}**")
        a("")
        a("Note: each /fix chord approximates the mean heading over its "
          "window (i.e. the heading at mid-window), so the gyro integral is "
          "evaluated midpoint-to-midpoint — from the initial window midpoint "
          "to the final window midpoint. Yaw accrued between the static end "
          "and the initial window midpoint is excluded: it is not visible "
          "to the /fix chords, and counting it would show up as a matching "
          "artifact rather than sensor disagreement. The turn is still in "
          "progress at bag end, hence the full-segment integral is larger.")
    else:
        a(f"## 4. Yaw consistency vs /fix displacement heading — **N/A**")
        a("")
        a(f"- not computable: need ≥2 `/fix` messages with ≥"
          f"{FIX_MIN_DISP_M} m displacement in both the initial "
          f"([static end + {FIX_INIT_LEAD_S} s, +{FIX_INIT_SPAN_S} s]) and "
          f"final (last {FIX_FINAL_SPAN_S} s) windows")
    a("")

    # --- verdict -------------------------------------------------------
    overall = "PASS" if res["all_pass"] else ("N/A" if res["tilt_pass"] and res["yaw_na"] else "FAIL")
    a(f"## Verdict — **{overall}**")
    a("")
    a(f"- gravity tilt < {TILT_PASS_DEG}°: "
      f"{'PASS' if res['tilt_pass'] else ('N/A' if static is None else 'FAIL')}")
    a(f"- yaw consistency ±{YAW_TOL_DEG:.0f}°: "
      f"{'PASS' if res['yaw_pass'] else ('N/A' if res['yaw_na'] else 'FAIL')}")
    if res["all_pass"]:
        a("- IMU frame identity is as expected: z-axis up (gravity along +z), "
          "yaw about z consistent with the GNSS displacement heading.")
    a("")
    return "\n".join(lines)


def run_one(mcap: Path, out_dir: Path, g: float = DEFAULT_G) -> Tuple[bool, Path]:
    """Validate one bag; write its report; return (all_pass, report_path)."""
    bag = read_bag(mcap)
    res = analyze_segment(bag, g)
    seg = segment_name(mcap)
    report_path = out_dir / f"{seg}_imu_frame_check.md"
    report_path.write_text(build_report(seg, mcap, res), encoding="utf-8")

    print(f"[{seg}] bag: {mcap}")
    print(f"[{seg}] imu: {res['n_imu']} msgs / {res['dur_s']:.2f} s "
          f"@ {res['rate_hz']:.1f} Hz; fix: {res['n_fix']} msgs (not RTK, ~13 m sigma)")
    static = res["static"]
    if static is not None:
        print(f"[{seg}] static: samples [{static['start']}, {static['end']}] "
              f"({static['n']} frames, t={static['t0']:.2f}-{static['t1']:.2f} s)")
    else:
        print(f"[{seg}] static: NONE (find_static found no window)")
    print(f"[{seg}] gravity tilt: {res['tilt_deg']:.2f} deg "
          f"({'PASS' if res['tilt_pass'] else 'FAIL'} < {TILT_PASS_DEG:.0f} deg)")
    print(f"[{seg}] gyro yaw (full segment): {res['yaw_full_deg']:.2f} deg")
    yc = res["yaw_check"]
    if yc is not None:
        print(f"[{seg}] yaw cross-check: gyro {yc['yaw_gyro_deg']:.2f} deg vs "
              f"/fix displacement heading change {yc['rotation_deg']:.2f} deg "
              f"-> diff {yc['diff_deg']:.2f} deg "
              f"({'PASS' if yc['pass'] else 'FAIL'} <= {YAW_TOL_DEG:.0f} deg)")
    else:
        print(f"[{seg}] yaw cross-check: N/A (/fix unusable)")
    print(f"[{seg}] verdict: {'PASS' if res['all_pass'] else 'FAIL'}")
    print(f"[{seg}] report: {report_path}")
    return bool(res["all_pass"]), report_path


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="IMU frame identity validation (gravity tilt + yaw "
                    "consistency vs /fix displacement heading) for one or "
                    "more mcap bags. Requires a ROS2 Humble environment "
                    "(source /opt/ros/humble/setup.bash).",
    )
    parser.add_argument("mcap", nargs="+", type=Path,
                        help="mcap bag path(s), e.g. data/hg_data_00047_*.mcap")
    parser.add_argument("-o", "--output", type=Path, default=Path("reports"),
                        help="output directory for <seg>_imu_frame_check.md "
                             "(default: reports/; created if missing)")
    parser.add_argument("--g", type=float, default=DEFAULT_G,
                        help=f"reference gravity magnitude m/s^2 "
                             f"(default {DEFAULT_G})")
    args = parser.parse_args(argv)

    args.output.mkdir(parents=True, exist_ok=True)
    rc = 0
    for mcap in args.mcap:
        try:
            ok, _ = run_one(mcap, args.output, g=args.g)
        except Exception as exc:  # noqa: BLE001 — CLI boundary
            print(f"ERROR: {mcap}: {exc}", file=sys.stderr)
            rc = 2
            continue
        if not ok:
            rc = 1
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
