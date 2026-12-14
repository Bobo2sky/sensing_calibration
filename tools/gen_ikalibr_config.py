"""iKalibr config generator for the G150 PoC (plan Task 8).

Given a recorded segment mcap and the vehicle EOL calibration directory,
write the iKalibr configuration trio under ``<out_dir>/<seg>/ikalibr/``:

* ``ikalibr-config.yaml``      — the solver config (cereal YAML layout)
* ``front_wide-intri.yaml``    — cereal camera intrinsics (fitted model)
* ``front_narrow-intri.yaml``  — cereal camera intrinsics (brown5)
* ``distortion_fit.json``      — per-model fit residuals + selection (written
  to ``outputs/<seg>/distortion_fit.json``)

Distortion model selection (per the task brief): same-model-family first so
MINS and iKalibr stay consistent — ``front_narrow`` uses ``brown5``
(``pinhole_brown_t2``); ``front_wide`` uses ``equi4`` (``pinhole_fisheye``)
when its fitted ``p95_px`` < 0.3 px (the same family the MINS generator
picks for this camera), otherwise ``brown5``.

Camera scale spline: ``LIN_POS_SPLINE`` — the plan's ``LIN_VEL_SPLINE`` is
unusable on this data (cameras at 10 Hz, below iKalibr's 29 Hz hard gate; the
program's own error message prescribes LIN_POS_SPLINE, see deviation D1 in
the Task 7 report and the golden hand-written config).

iKalibr ``disto_param`` packing: ``pinhole_brown_t2`` stores
``[k1, k2, k3, t1, t2]`` while ``calib_io``'s brown5 fit is ordered
``[k1, k2, p1, p2, k3]`` — the generator reorders.  ``pinhole_fisheye``
stores ``[k1, k2, k3, k4]`` (equi4 order).

All paths written into the config are absolute (plan Global Constraints).
"""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Dict, Optional

import yaml

from tools.calib_io import CameraIntrinsics, FitResult, fit_all, load_intrinsics

__all__ = ["generate", "select_distortion_model"]

CEREAL_HEADER = """\
# iKalibr: Unified Targetless Spatiotemporal Calibration Framework
# Copyright 2024, the School of Geodesy and Geomatics (SGG), Wuhan University, China
# https://github.com/Unsigned-Long/iKalibr.git
#
# Author: Shuolong Chen (shlchen@whu.edu.cn)
# GitHub: https://Unsigned-Long
#  ORCID: 0000-0002-5283-9057
#
# Purpose: See .h/.hpp file.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# * Redistributions of source code must retain the above copyright notice,
#   this list of conditions and the following disclaimer.
# * Redistributions in binary form must reproduce the above copyright notice,
#   this list of conditions and the following disclaimer in the documentation
#   and/or other materials provided with the distribution.
# * The names of its contributors can not be
#   used to endorse or promote products derived from this software without
#   specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.
"""

# (calib frame, ros topic) of the two PoC cameras, in config order.
CAMERAS = (
    ("cam_front_wide", "/sensing/camera/front_wide/image_compressed"),
    ("cam_front_narrow", "/sensing/camera/front_narrow/image_compressed"),
)

# segment id from the mcap filename: hg_data_<seg>_...
SEG_RE = re.compile(r"hg_data_(\d+)_")


def _float_repr(v: float) -> str:
    """Round-trip-exact shortest representation for config values."""
    return repr(float(v))


def select_distortion_model(frame: str, fits: Dict[str, FitResult]) -> str:
    """Pick the reduced distortion model for one camera (see module docstring)."""
    if frame == "cam_front_wide":
        return "equi4" if fits["equi4"].p95_px < 0.3 else "brown5"
    return "brown5"


def _cereal_intrinsics(intr: CameraIntrinsics, fit: FitResult, model: str) -> str:
    """Render one cereal pinhole intrinsics file body for the fitted model."""
    if model == "brown5":
        # iKalibr pinhole_brown_t2: [k1, k2, k3, t1, t2]; fit is [k1, k2, p1, p2, k3]
        k1, k2, p1, p2, k3 = (float(v) for v in fit.params)
        disto = [k1, k2, k3, p1, p2]
        poly_name = "pinhole_brown_t2"
        disto_comment = "# k1, k2, k3, t1, t2"
    else:  # equi4
        disto = [float(v) for v in fit.params]
        poly_name = "pinhole_fisheye"
        disto_comment = "# k1, k2, k3, k4"
    return (
        CEREAL_HEADER
        + "\n"
        + "Intrinsics:\n"
        + "  # polymorphic pointers point to a base class and also point to objects of derived classes\n"
        + "  # don't care about this field\n"
        + "  polymorphic_id: 2147483649\n"
        + "  # the camera model type, supported models are:\n"
        + "  # (1) pinhole_brown_t2: k1, k2, k3, t1, t2\n"
        + "  # (2)  pinhole_fisheye: k1, k2, k3, k4\n"
        + f"  polymorphic_name: {poly_name}\n"
        + "  ptr_wrapper:\n"
        + "    # don't care about this field\n"
        + "    id: 2147483649\n"
        + "    data:\n"
        + f"      img_width: {intr.width}\n"
        + f"      img_height: {intr.height}\n"
        + "      # fx, fy\n"
        + "      focal_length:\n"
        + f"        - {_float_repr(intr.fx)}\n"
        + f"        - {_float_repr(intr.fy)}\n"
        + "      # cx, cy\n"
        + "      principal_point:\n"
        + f"        - {_float_repr(intr.cx)}\n"
        + f"        - {_float_repr(intr.cy)}\n"
        + f"      {disto_comment}\n"
        + "      disto_param:\n"
        + "".join(f"        - {_float_repr(v)}\n" for v in disto)
    )


def _main_config(
    mcap: Path, seg: str, intri_paths: Dict[str, Path], imu_intri: Path, output_root: Path
) -> str:
    """Render ikalibr-config.yaml — the parameterized golden template."""
    wide, narrow = intri_paths["cam_front_wide"], intri_paths["cam_front_narrow"]
    return f"""Configor:
  DataStream:
    IMUTopics:
      - key: "/imu/data"
        value:
          Type: "SENSOR_IMU"
          Intrinsics: "{imu_intri}"
          AcceWeight: 17.68
          GyroWeight: 57.66
    RadarTopics: []
    LiDARTopics:
      - key: "/sensing/lidar/front/pointcloud_raw"
        value:
          Type: "PANDAR_XT_POINTS"
          Weight: 60.0
    RGBDTopics: []
    EventTopics: []
    CameraTopics:
      - key: "/sensing/camera/front_wide/image_compressed"
        value:
          Type: "SENSOR_IMAGE_COMP_GS"
          Intrinsics: "{wide}"
          Weight: 50.0
          TrackLengthMin: 5
          # velocity-spline cameras need > 30 Hz; this bag's cameras run at
          # 10 Hz, so LIN_POS_SPLINE (SfM-based) is the program's own
          # prescribed fallback (deviation D1, Task 7 report).
          ScaleSplineType: LIN_POS_SPLINE
      - key: "/sensing/camera/front_narrow/image_compressed"
        value:
          Type: "SENSOR_IMAGE_COMP_GS"
          Intrinsics: "{narrow}"
          Weight: 50.0
          TrackLengthMin: 5
          # see front_wide note above
          ScaleSplineType: LIN_POS_SPLINE
    ReferIMU: "/imu/data"
    BagPath: "{mcap}"
    BeginTime: -1
    Duration: -1
    OutputPath: "{output_root / seg / 'ikalibr'}"
  Prior:
    GravityNorm: 9.79
    SpatTempPrioriPath: ""
    OptTemporalParams: false
    TimeOffsetPadding: 0.10
    ReadoutTimePadding: 0.01
    MapDownSample: 0.05
    KnotTimeDist:
      SO3Spline: 0.05
      ScaleSpline: 0.05
    NDTLiDAROdometer:
      Resolution: 1.0
      KeyFrameDownSample: 0.1
    LiDARDataAssociate:
      MapDownSample: 0.05
      PointToSurfelMax: 0.1
      PlanarityMin: 0.6
  Preference:
    UseCudaInSolving: false
    Outputs:
      - NONE
    OutputDataFormat: "YAML"
    ThreadsToUse: -1
    SplineScaleInViewer: 3.0
    CoordSScaleInViewer: 0.3

# timestamp_convention: exposure_start
# (image header stamps carry the exposure-start convention observed in this
# data; recorded here per plan Task 8, referenced by the compare report)
"""


def generate(mcap: Path, calib_dir: Path, out_dir: Path) -> Dict[str, Path]:
    """Generate the iKalibr config trio for one segment.

    Returns the written paths keyed as ``config`` / ``front_wide_intri`` /
    ``front_narrow_intri`` / ``distortion_fit``.
    """
    mcap = Path(mcap).resolve()
    match = SEG_RE.search(mcap.name)
    if match is None:
        raise ValueError(f"cannot parse a segment id from {mcap.name!r}")
    seg = match.group(1)
    repo = Path(__file__).resolve().parent.parent
    calib_dir = Path(calib_dir)
    out_dir = Path(out_dir).resolve()
    folder = out_dir / seg / "ikalibr"
    folder.mkdir(parents=True, exist_ok=True)

    # fit the reduced distortion models against the authoritative rational model
    intrinsics = {frame: load_intrinsics(calib_dir, frame) for frame, _ in CAMERAS}
    fits = {frame: fit_all(intr) for frame, intr in intrinsics.items()}
    selection = {frame: select_distortion_model(frame, f) for frame, f in fits.items()}

    intri_paths: Dict[str, Path] = {}
    for frame, _ in CAMERAS:
        model = selection[frame]
        path = folder / f"{frame.replace('cam_', '')}-intri.yaml"
        path.write_text(_cereal_intrinsics(intrinsics[frame], fits[frame][model], model))
        intri_paths[frame] = path

    # the imu intrinsics file: zero-bias template copy (repo iKalibr template)
    imu_intri = folder / "imu-intri.yaml"
    template = repo / "src" / "iKalibr" / "config" / "imu-intri.yaml"
    if not imu_intri.is_file():
        imu_intri.write_text(template.read_text())

    config_path = folder / "ikalibr-config.yaml"
    output_root = repo / "outputs"
    config_path.write_text(
        _main_config(mcap, seg, intri_paths, imu_intri, output_root)
    )

    # residuals for every model of every camera + the selection conclusion
    payload: Dict[str, object] = {}
    for frame, frame_fits in fits.items():
        payload[frame] = {
            model: {
                "params": [float(v) for v in fit.params],
                "p95_px": fit.p95_px,
                "max_px": fit.max_px,
                "roi80_max_px": fit.roi80_max_px,
            }
            for model, fit in frame_fits.items()
        }
    payload["selection"] = dict(selection)
    fit_path = output_root / seg / "distortion_fit.json"
    fit_path.parent.mkdir(parents=True, exist_ok=True)
    fit_path.write_text(json.dumps(payload, indent=2) + "\n")

    return {
        "config": config_path,
        "front_wide_intri": intri_paths["cam_front_wide"],
        "front_narrow_intri": intri_paths["cam_front_narrow"],
        "distortion_fit": fit_path,
    }
