"""MINS ROS2 subscribe-mode config generator for the G150 PoC.

Given one recorded segment mcap and the vehicle EOL calibration directory,
this writes the OpenCV FileStorage config group that ``ros2 run mins
subscribe <config.yaml>`` consumes (live-topic / subscribe mode — no bag
replay happens inside MINS; the segment bag is replayed externally with
``ros2 bag play``):

    <out_dir>/<seg>/mins/config.yaml            # sub-file references
    <out_dir>/<seg>/mins/config_system.yaml     # sys block
    <out_dir>/<seg>/mins/config_imu.yaml        # imu block
    <out_dir>/<seg>/mins/config_camera.yaml     # cam + cam0/cam1 blocks
    <out_dir>/<seg>/mins/config_lidar.yaml      # lidar + lidar0 blocks
    <out_dir>/<seg>/mins/config_estimator.yaml  # est + intr_ori/intr_pos
    <out_dir>/<seg>/mins/config_init.yaml       # init block

Only sensors of the PoC scope are configured (IMU + front lidar + the two
front cameras).  GPS / wheel / vicon / simulation stay disabled because the
MINS option loaders treat a missing ``config_*.yaml`` as "sensor off" — so no
``config_gps`` key is emitted and the surround lidar topic never appears.

Conventions and decisions (verified against the MINS option loaders):

* Extrinsics: the MINS config key ``T_imu_cam`` / ``T_imu_lidar`` holds the
  transform that maps *sensor-frame coordinates into the IMU frame*
  (``OptionsCamera::load_i`` / ``OptionsLidar::load_i`` internally invert it
  into the PoseJPL sensor state).  The vehicle IMU frame is ``base_link``
  itself (T_base_imu = identity, Task 4 verified), so the prior equals the
  EOL ``T_base_sensor.to_matrix4()`` straight from
  ``calib_io.load_extrinsics`` — written elementwise at full double precision
  and round-trip tested to 1e-9.
* Distortion: MINS supports only ``radtan`` (k1, k2, p1, p2) and
  ``equidistant`` (k1..k4).  Both are fitted per camera via
  ``calib_io.fit_distortion`` and the family with the lower full-image
  ``p95_px`` residual is written (front_wide -> equidistant: radtan4 p95
  ~1.49 px / max ~11 px is unusable; front_narrow -> radtan: p95 ~0.20 px).
* ``path_bag`` is a *required* key of the MINS ``sys`` block (missing keys
  make ``mins subscribe`` exit with "unable to parse all parameters"), but
  subscribe mode never reads it — it is filled with the segment mcap
  absolute path so the config is also directly reusable in ``run_bag`` mode.
* File format: hand-written OpenCV FileStorage YAML.  Two parser-quirk rules
  are enforced by :func:`_fmt_float`: every float literal carries a decimal
  point in the mantissa and a signed exponent (pyyaml's YAML-1.1 float
  resolver otherwise returns *strings* for values like ``1e-6``), and the
  first line must be the exact marker ``%YAML:1.0`` for cv::FileStorage to
  open the file at all.  Both parsers are exercised in the tests (pyyaml
  and ``cv2.FileStorage`` readback).
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Dict, List

import numpy as np

from tools.calib_io import (
    CameraIntrinsics,
    SE3,
    fit_distortion,
    load_extrinsics,
    load_intrinsics,
)

__all__ = ["generate"]

# ---------------------------------------------------------------------------
# Segment / sensor wiring (Global Constraints of the PoC plan)
# ---------------------------------------------------------------------------

LIDAR_FRAME = "lidar_front"
LIDAR_TOPIC = "/sensing/lidar/front/pointcloud_raw"
IMU_TOPIC = "/imu/data"

# cam0 = front_wide, cam1 = front_narrow (MINS camera indexing order).
CAMERA_FRAMES = ("cam_front_wide", "cam_front_narrow")
CAMERA_TOPICS = {
    "cam_front_wide": "/sensing/camera/front_wide/image_compressed",
    "cam_front_narrow": "/sensing/camera/front_narrow/image_compressed",
}

# IMU noise from the segment's static-window measurement (plan Global
# Constraints); bias terms copied from the euroc_mav template config.
GYRO_NOISE = 1.7e-3
ACCEL_NOISE = 0.02
GYRO_BIAS = 1.9393e-05
ACCEL_BIAS = 3.0000e-03
GRAVITY_MAG = 9.79

# ---------------------------------------------------------------------------
# OpenCV FileStorage YAML emitter
# ---------------------------------------------------------------------------


def _fmt_float(value: float) -> str:
    """Format a float so both pyyaml and cv::FileStorage parse it as float.

    pyyaml's YAML-1.1 float resolver requires a decimal point in the
    mantissa *and* an explicit sign in the exponent: ``1e-6`` parses as the
    string "1e-6" while ``1.0e-06`` parses as a float.  ``repr`` round-trips
    the double exactly; only the missing dot / missing sign are patched back
    in, which does not change the parsed value.
    """
    s = repr(float(value))
    if "e" in s or "E" in s:
        mantissa, _, exponent = s.partition("e")
        if "." not in mantissa:
            mantissa += ".0"
        if exponent and exponent[0] not in "+-":
            exponent = "+" + exponent
        s = mantissa + "e" + exponent
    return s


def _fmt_scalar(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return _fmt_float(value)
    if isinstance(value, str):
        escaped = value.replace('"', '\\"')
        return f'"{escaped}"'
    raise TypeError(f"cannot serialize {type(value).__name__} as FileStorage YAML")


def _fmt_row(values) -> str:
    return "[" + ", ".join(_fmt_scalar(v) for v in values) + "]"


def _emit(key: str, value, lines: List[str], indent: int = 0) -> None:
    pad = "  " * indent
    if isinstance(value, dict):
        lines.append(f"{pad}{key}:")
        for k, v in value.items():
            _emit(k, v, lines, indent + 1)
    elif isinstance(value, list) and value and isinstance(value[0], list):
        # matrix rows (e.g. T_imu_lidar): block sequence of flow rows
        lines.append(f"{pad}{key}:")
        for row in value:
            lines.append(f"{pad}  - {_fmt_row(row)}")
    elif isinstance(value, list):
        lines.append(f"{pad}{key}: {_fmt_row(value)}")
    else:
        lines.append(f"{pad}{key}: {_fmt_scalar(value)}")


def _write_file(path: Path, tree: dict, comments: List[str] = ()) -> Path:
    lines = ["%YAML:1.0"]
    lines.extend(f"# {c}" for c in comments)
    for key, value in tree.items():
        _emit(key, value, lines, 0)
    path.write_text("\n".join(lines) + "\n")
    return path


# ---------------------------------------------------------------------------
# Config block builders
# ---------------------------------------------------------------------------


def _matrix_rows(T) -> List[List[float]]:
    return [[float(v) for v in row] for row in np.asarray(T)]


def _select_distortion_model(intr: CameraIntrinsics):
    """Pick the MINS distortion family for one camera.

    Both families available in MINS are fitted against the authoritative
    rational_polynomial model and the one with the lower full-image pixel
    residual p95 wins (ties -> radtan).  Returns the MINS model name and the
    four coefficients to write into ``distortion_coeffs``.
    """
    radtan = fit_distortion(intr, "radtan4")
    equi = fit_distortion(intr, "equi4")
    if radtan.p95_px <= equi.p95_px:
        return "radtan", [float(v) for v in radtan.params]
    return "equidistant", [float(v) for v in equi.params]


def _system_config(mcap: Path, seg: str) -> dict:
    out_base = f"MINS_DIR/../../../../outputs/{seg}/mins"
    return {
        "sys": {
            "verbosity": 1,
            "save_timing": False,
            "path_timing": f"{out_base}/timing.time",
            "save_state": False,
            "path_state": f"{out_base}/state/",
            "save_trajectory": False,
            "path_trajectory": f"{out_base}/trajectory.txt",
            "save_prints": False,
            "exp_id": 0,
            # required key of the MINS sys block; subscribe mode ignores it
            # (data comes from live topics) — filled with the segment bag.
            "path_bag": str(mcap),
            "bag_start": 0,
            "bag_durr": -1,
        }
    }


def _imu_config() -> dict:
    return {
        "imu": {
            "accel_noise": ACCEL_NOISE,
            "accel_bias": ACCEL_BIAS,
            "gyro_noise": GYRO_NOISE,
            "gyro_bias": GYRO_BIAS,
            "topic": IMU_TOPIC,
        }
    }


def _camera_config(cameras) -> dict:
    cam = {
        "enabled": True,
        "max_n": 2,
        "use_stereo": False,
        "do_calib_ext": True,
        "do_calib_int": False,
        "do_calib_dt": False,
        "n_pts": 200,
        "fast": 20,
        "grid_x": 20,
        "grid_y": 20,
        "min_px_dist": 15,
        "knn": 0.70,
        "downsample": False,
        "histogram_method": "HISTOGRAM",
        "max_slam": 50,
        "max_msckf": 50,
        "feat_rep": "GLOBAL_3D",
        "init_cov_dt": 1e-4,
        "init_cov_ex_o": 1e-6,
        "init_cov_ex_p": 1e-6,
        "init_cov_in_k": 1e-1,
        "init_cov_in_c": 1e-1,
        "init_cov_in_r": 1e-5,
        "sigma_px": 1,
        "chi2_mult": 1,
    }
    tree = {"cam": cam}
    for i, (intr, prior, model, coeffs) in enumerate(cameras):
        tree[f"cam{i}"] = {
            "timeoffset": 0.0,
            "T_imu_cam": _matrix_rows(prior.to_matrix4()),
            "intrinsics": [intr.fx, intr.fy, intr.cx, intr.cy],
            "distortion_coeffs": coeffs,
            "distortion_model": model,
            "resolution": [intr.width, intr.height],
            "topic": CAMERA_TOPICS[intr.frame_id],
            "compressed": True,
        }
    return tree


def _lidar_config(prior: SE3) -> dict:
    return {
        "lidar": {
            "enabled": True,
            "max_n": 1,
            "do_calib_dt": False,
            "do_calib_ext": True,
            "init_cov_dt": 1e-4,
            "init_cov_ex_o": 1e-6,
            "init_cov_ex_p": 1e-6,
            "max_range": 80.0,
            "min_range": 1.5,
            "chi2_mult": 1,
            "raw_do_downsample": True,
            "raw_downsample_size": 2.0,
            "raw_noise": 0.1,
            "raw_remove_motion_blur": False,
            "raw_point_dt": 1e-6,
            "map_do_downsample": True,
            "map_downsample_size": 0.5,
            "map_noise": 0.1,
            "map_ngbr_num": 5,
            "map_ngbr_max_d": 10.0,
            "map_decay_time": 30,
            "map_decay_dist": 30,
            "map_use_icp": False,
            "map_icp_dist": 30,
            "plane_max_p2pd": 0.1,
            "plane_max_condi": 200.0,
        },
        "lidar0": {
            "timeoffset": 0.0,
            "T_imu_lidar": _matrix_rows(prior.to_matrix4()),
            "topic": LIDAR_TOPIC,
        },
    }


# interpolation-error slope tables (template values copied verbatim from
# src/MINS/mins/config/euroc_mav/config_estimator.yaml — required because
# use_pol_cov is true and OptionsEstimator looks up the clone-rate row).
_INTR_ORI = {
    "Hz_4": [0.05040, 0.03465, 0.03303, 0.03510, 0.04842],
    "Hz_5": [0.03060, 0.01953, 0.01800, 0.01791, 0.02016],
    "Hz_6": [0.02349, 0.01359, 0.01224, 0.01179, 0.01224],
    "Hz_7": [0.01800, 0.00954, 0.00837, 0.00801, 0.00801],
    "Hz_9": [0.00464, 0.00220, 0.00188, 0.00184, 0.00184],
    "Hz_10": [0.00288, 0.00126, 0.00108, 0.00102, 0.00102],
    "Hz_15": [0.00138, 0.00066, 0.00063, 0.00069, 0.00087],
    "Hz_20": [0.00084, 0.00012, 0.00006, 0.00003, 0.00003],
    "Hz_25": [0.00051, 0.00012, 0.00009, 0.00009, 0.00009],
    "Hz_30": [0.00036, 0.00006, 0.00003, 0.00003, 0.00003],
}
_INTR_POS = {
    "Hz_4": [0.05463, 0.02493, 0.02160, 0.02079, 0.02124],
    "Hz_5": [0.03501, 0.01422, 0.01197, 0.01125, 0.01098],
    "Hz_6": [0.02538, 0.00936, 0.00792, 0.00765, 0.00765],
    "Hz_7": [0.01899, 0.00648, 0.00549, 0.00531, 0.00531],
    "Hz_9": [0.00524, 0.00100, 0.00088, 0.00084, 0.00084],
    "Hz_10": [0.00312, 0.00087, 0.00072, 0.00066, 0.00066],
    "Hz_15": [0.00144, 0.00021, 0.00018, 0.00015, 0.00015],
    "Hz_20": [0.00084, 0.00009, 0.00006, 0.00003, 0.00003],
    "Hz_25": [0.00054, 0.00006, 0.00003, 0.00003, 0.00003],
    "Hz_30": [0.00036, 0.00003, 0.00003, 0.00003, 0.00000],
}


def _estimator_config() -> dict:
    return {
        "est": {
            "gravity_mag": GRAVITY_MAG,
            "clone_freq": 20,
            "window_size": 1.0,
            "intr_order": 3,
            "intr_error_mlt": 1.00,
            "intr_error_ori_thr": 0.007,
            "intr_error_pos_thr": 0.003,
            "intr_error_thr_mlt": 1.0,
            "dt_extrapolation": 0.01,
            "use_imu_res": True,
            "use_imu_cov": False,
            "use_pol_cov": True,
            "dynamic_cloning": False,
        },
        "intr_ori": _INTR_ORI,
        "intr_pos": _INTR_POS,
    }


def _init_config() -> dict:
    return {
        "init": {
            "window_time": 2.0,
            # IMU-init needs a jerk: newest window's accel std above this
            # threshold while the older window stays below it.  The G150 data
            # ramps smoothly into a steady turn (measured peak 0.656), so the
            # euroc_mav template value 1.5 never trips — use 0.5 instead
            # (static-window std is ~0.02, still a clear static/dynamic gap).
            "imu_thresh": 0.5,
            "imu_only_init": True,
            "use_gt": False,
            "cov_size": 1e-3,
        }
    }


# ---------------------------------------------------------------------------
# Public entry point
# ---------------------------------------------------------------------------


def _segment_id(mcap: Path) -> str:
    """Derive the segment id (e.g. ``00047``) from the mcap filename."""
    m = re.search(r"hg_data_(\d+)", mcap.name)
    if m:
        return m.group(1)
    m = re.search(r"(\d{3,})", mcap.stem)
    if m:
        return m.group(1)
    raise ValueError(f"cannot derive a segment id from mcap filename: {mcap}")


def generate(mcap: Path, calib_dir: Path, out_dir: Path) -> Dict[str, Path]:
    """Write the MINS subscribe-mode config group for one segment.

    Args:
        mcap: recorded segment bag (``data/hg_data_<seg>_*.mcap``); used for
            the segment id and recorded as ``sys.path_bag``.
        calib_dir: vehicle EOL calibration directory
            (``calib/calibration/sensing``).
        out_dir: configs root; files land in ``<out_dir>/<seg>/mins/``.

    Returns:
        Mapping of sub-config name (file stem) to written path, e.g.
        ``{"config": ..., "config_system": ..., ...}``.
    """
    mcap = Path(mcap).resolve()
    calib_dir = Path(calib_dir)
    seg = _segment_id(mcap)
    folder = Path(out_dir) / seg / "mins"
    folder.mkdir(parents=True, exist_ok=True)

    lidar_prior = load_extrinsics(calib_dir, LIDAR_FRAME)
    cameras = []
    for frame in CAMERA_FRAMES:
        intr = load_intrinsics(calib_dir, frame)
        prior = load_extrinsics(calib_dir, frame)
        model, coeffs = _select_distortion_model(intr)
        cameras.append((intr, prior, model, coeffs))

    files = {
        "config.yaml": (
            ["MINS subscribe-mode config (G150 offline calibration PoC)"],
            {
                "config_system": "config_system.yaml",
                "config_estimator": "config_estimator.yaml",
                "config_camera": "config_camera.yaml",
                "config_imu": "config_imu.yaml",
                "config_lidar": "config_lidar.yaml",
                "config_init": "config_init.yaml",
            },
        ),
        "config_system.yaml": (
            ["subscribe mode: data comes from live topics (ros2 bag play); path_bag is unused"],
            _system_config(mcap, seg),
        ),
        "config_imu.yaml": (
            [
                "noise from the segment static window (plan Global Constraints);",
                "bias terms are euroc_mav template values",
            ],
            _imu_config(),
        ),
        "config_camera.yaml": (
            [
                "timestamp_convention: exposure_start",
                "cam0 = front_wide, cam1 = front_narrow; models: "
                + ", ".join(f"cam{i}={m}" for i, (_, _, m, _) in enumerate(cameras)),
            ],
            _camera_config(cameras),
        ),
        "config_lidar.yaml": (
            ["AT128 front lidar only — no other lidars configured"],
            _lidar_config(lidar_prior),
        ),
        "config_estimator.yaml": (
            ["intr_ori/intr_pos slope tables copied from the euroc_mav template"],
            _estimator_config(),
        ),
        "config_init.yaml": (["imu-only initialization (no GNSS in V1)"], _init_config()),
    }

    paths: Dict[str, Path] = {}
    for filename, (comments, tree) in files.items():
        stem = filename[: -len(".yaml")]
        paths[stem] = _write_file(folder / filename, tree, comments)
    return paths
