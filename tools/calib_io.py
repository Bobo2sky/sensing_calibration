"""Calibration file parsing and distortion model reduction for the G150 PoC.

This module is the single source of truth for reading the vehicle EOL
calibration YAMLs (``calib/calibration/sensing/*.extrinsics.yaml`` and
``*.intrinsics.yaml``) and for numerically reducing the full 8-coefficient
OpenCV ``rational_polynomial`` distortion model to the reduced models
supported by the target estimators (MINS / iKalibr):

* ``brown5``  -> ``[k1, k2, p1, p2, k3]``    (Brown-Conrady, iKalibr pinhole_brown_t2)
* ``radtan4``  -> ``[k1, k2, p1, p2]``      (MINS radtan)
* ``equi4``    -> ``[k1, k2, k3, k4]``      (equidistant / fisheye, MINS equidistant
                                              and iKalibr pinhole_fisheye)

Distortion fitting strategy (per the PoC design): sample the full image pixel
grid, map it to normalized coordinates, evaluate the OpenCV rational model as
ground truth, then fit each reduced model with
``scipy.optimize.least_squares`` (pixel-unit residuals).  Reported statistics
per model are the residual p95, the full-image max and the max over the
central 80% ROI of the image (``roi80_max_px``).

Coefficient packing convention: the 8-entry ``distortion_coefficients``
vector follows the OpenCV rational order
``[k1, k2, p1, p2, k3, k4, k5, k6]`` (numerator ``1 + k1 r^2 + k2 r^4 +
k3 r^6``, denominator ``1 + k4 r^2 + k5 r^4 + k6 r^6``, plus tangential
``p1, p2``).  Positions 2/3 hold the tangential terms, which for the G150
EOL files are ~1e-4 while the radial terms are O(1) — this was verified
against every camera file before fixing the convention.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict

import numpy as np
import yaml
from scipy.optimize import least_squares

__all__ = [
    "SE3",
    "CameraIntrinsics",
    "FitResult",
    "load_extrinsics",
    "load_intrinsics",
    "fit_distortion",
    "fit_all",
    "write_fit_report",
    "distort_rational",
    "distort_brown",
    "distort_equidistant",
]

# Reduced distortion models supported by fit_distortion()/fit_all().
MODEL_NAMES = ("brown5", "radtan4", "equi4")


@dataclass
class SE3:
    """Rigid transform built from a translation and a quaternion (x, y, z, w).

    Represents ``T_parent_child`` as stored in the EOL extrinsics YAMLs
    (``parent_frame -> child_frame``); ``to_matrix4()`` maps child-frame
    coordinates into the parent frame.
    """

    translation: np.ndarray  # (3,)
    quat_xyzw: np.ndarray  # (4,)

    def to_matrix4(self) -> np.ndarray:
        """Return the 4x4 homogeneous transform."""
        T = np.eye(4)
        T[:3, :3] = quat_to_rotmat(self.quat_xyzw)
        T[:3, 3] = np.asarray(self.translation, dtype=np.float64).reshape(3)
        return T

    def inv(self) -> "SE3":
        """Return the inverse transform as a new SE3.

        For a rotation quaternion the inverse rotation is the conjugate
        ``(-x, -y, -z, w)``; the translation inverts as ``-R^T t``.
        """
        quat = np.asarray(self.quat_xyzw, dtype=np.float64).reshape(4)
        R = quat_to_rotmat(quat)
        t = np.asarray(self.translation, dtype=np.float64).reshape(3)
        return SE3(translation=-(R.T @ t), quat_xyzw=np.concatenate([-quat[:3], quat[3:4]]))


@dataclass
class CameraIntrinsics:
    """Pinhole intrinsics + full rational_polynomial distortion vector."""

    fx: float
    fy: float
    cx: float
    cy: float
    d: np.ndarray  # (8,) OpenCV rational order [k1, k2, p1, p2, k3, k4, k5, k6]
    width: int
    height: int
    frame_id: str


@dataclass
class FitResult:
    """Result of fitting one reduced distortion model.

    ``p95_px`` / ``max_px`` / ``roi80_max_px`` are pixel-unit residual
    statistics against the full rational_polynomial ground truth over the
    full image pixel grid; ``roi80_max_px`` is the max over the central 80%
    ROI (the middle 80% of both image axes).
    """

    params: np.ndarray
    p95_px: float
    max_px: float
    roi80_max_px: float


def quat_to_rotmat(q_xyzw: np.ndarray) -> np.ndarray:
    """Convert a quaternion (x, y, z, w) to a 3x3 rotation matrix.

    The quaternion is normalized first so slightly non-unit EOL quaternions
    still yield a proper orthonormal rotation.
    """
    q = np.asarray(q_xyzw, dtype=np.float64).reshape(4)
    q = q / np.linalg.norm(q)
    x, y, z, w = q
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ]
    )


def load_extrinsics(calib_dir: Path, frame: str) -> SE3:
    """Load ``<calib_dir>/<frame>.extrinsics.yaml`` into an SE3.

    ``calib_dir`` is the sensing calibration directory
    (``calib/calibration/sensing``).  The YAML stores ``transform.translation``
    and ``transform.rotation_quaternion`` with x/y/z/w members.
    """
    path = Path(calib_dir) / f"{frame}.extrinsics.yaml"
    data = yaml.safe_load(path.read_text())
    child = str(data.get("child_frame", frame))
    if child != frame:
        raise ValueError(f"{path}: child_frame {child!r} does not match requested frame {frame!r}")
    tf = data["transform"]
    tr = tf["translation"]
    q = tf["rotation_quaternion"]
    return SE3(
        translation=np.array([tr["x"], tr["y"], tr["z"]], dtype=np.float64),
        quat_xyzw=np.array([q["x"], q["y"], q["z"], q["w"]], dtype=np.float64),
    )


def load_intrinsics(calib_dir: Path, frame: str) -> CameraIntrinsics:
    """Load ``<calib_dir>/<frame>.intrinsics.yaml`` into CameraIntrinsics."""
    path = Path(calib_dir) / f"{frame}.intrinsics.yaml"
    data = yaml.safe_load(path.read_text())
    K = data["intrinsics"]
    d = np.asarray(data["distortion_coefficients"], dtype=np.float64).reshape(-1)
    if d.size != 8:
        raise ValueError(
            f"{path}: expected 8 rational_polynomial distortion coefficients, got {d.size}"
        )
    return CameraIntrinsics(
        fx=float(K["fx"]),
        fy=float(K["fy"]),
        cx=float(K["cx"]),
        cy=float(K["cy"]),
        d=d,
        width=int(data["image_width"]),
        height=int(data["image_height"]),
        frame_id=frame,
    )


def distort_rational(x: np.ndarray, y: np.ndarray, d: np.ndarray):
    """OpenCV rational_polynomial distortion on normalized coordinates.

    ``d = [k1, k2, p1, p2, k3, k4, k5, k6]``:
    numerator ``1 + k1 r^2 + k2 r^4 + k3 r^6`` over denominator
    ``1 + k4 r^2 + k5 r^4 + k6 r^6``, plus tangential p1/p2 terms.
    """
    k1, k2, p1, p2, k3, k4, k5, k6 = d
    r2 = x * x + y * y
    r4 = r2 * r2
    r6 = r4 * r2
    scale = (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / (1.0 + k4 * r2 + k5 * r4 + k6 * r6)
    xd = x * scale + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * scale + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return xd, yd


def distort_brown(x: np.ndarray, y: np.ndarray, params: np.ndarray):
    """Brown-Conrady distortion on normalized coordinates.

    ``params = [k1, k2, p1, p2]`` (radtan4) or ``[k1, k2, p1, p2, k3]``
    (brown5): radial ``1 + k1 r^2 + k2 r^4 (+ k3 r^6)`` plus tangential p1/p2.
    """
    k1, k2, p1, p2 = params[0], params[1], params[2], params[3]
    k3 = params[4] if len(params) >= 5 else 0.0
    r2 = x * x + y * y
    r4 = r2 * r2
    r6 = r4 * r2
    scale = 1.0 + k1 * r2 + k2 * r4 + k3 * r6
    xd = x * scale + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x)
    yd = y * scale + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y
    return xd, yd


def distort_equidistant(x: np.ndarray, y: np.ndarray, params: np.ndarray):
    """Equidistant (fisheye / Kannala-Brandt) distortion on normalized coords.

    ``params = [k1, k2, k3, k4]``:
    ``theta_d = theta * (1 + k1 t^2 + k2 t^4 + k3 t^6 + k4 t^8)`` with
    ``theta = atan(r)``; points are scaled by ``theta_d / r`` (1 at r == 0).
    """
    k1, k2, k3, k4 = params
    r = np.sqrt(x * x + y * y)
    theta = np.arctan(r)
    t2 = theta * theta
    theta_d = theta * (1.0 + k1 * t2 + k2 * t2 * t2 + k3 * t2 ** 3 + k4 * t2 ** 4)
    with np.errstate(divide="ignore", invalid="ignore"):
        scale = np.where(r > 0.0, theta_d / r, 1.0)
    return x * scale, y * scale


def _pixel_grid(intr: CameraIntrinsics):
    """Full image pixel grid and its normalized coordinates (H, W each)."""
    u = np.arange(intr.width, dtype=np.float64)
    v = np.arange(intr.height, dtype=np.float64)
    uu, vv = np.meshgrid(u, v)
    x = (uu - intr.cx) / intr.fx
    y = (vv - intr.cy) / intr.fy
    return uu, vv, x, y


def fit_distortion(intr: CameraIntrinsics, model: str) -> FitResult:
    """Fit one reduced distortion model to the full rational model of ``intr``.

    The full image pixel grid is sampled as normalized coordinates; the
    rational_polynomial model (``intr.d``) provides the ground-truth
    distorted pixels, and ``scipy.optimize.least_squares`` minimizes the
    pixel-unit residuals of the reduced ``model`` against that target.
    """
    if model not in MODEL_NAMES:
        raise ValueError(f"unknown distortion model {model!r}; expected one of {MODEL_NAMES}")

    uu, vv, x, y = _pixel_grid(intr)
    x_gt, y_gt = distort_rational(x, y, intr.d)
    u_gt = x_gt * intr.fx + intr.cx
    v_gt = y_gt * intr.fy + intr.cy

    if model == "equi4":
        distort = lambda p: distort_equidistant(x, y, p)
        p0 = np.zeros(4)
    else:
        distort = lambda p: distort_brown(x, y, p)
        # Warm start from the rational coefficients: [k1, k2, p1, p2(, k3)].
        p0 = np.array([intr.d[0], intr.d[1], intr.d[2], intr.d[3]])
        if model == "brown5":
            p0 = np.append(p0, intr.d[4])

    def residual(p: np.ndarray) -> np.ndarray:
        xd, yd = distort(p)
        return np.concatenate(
            [((xd * intr.fx + intr.cx) - u_gt).ravel(), ((yd * intr.fy + intr.cy) - v_gt).ravel()]
        )

    sol = least_squares(
        residual,
        p0,
        method="trf",
        x_scale="jac",
        ftol=1e-12,
        xtol=1e-12,
        gtol=1e-12,
    )

    xd, yd = distort(sol.x)
    du = (xd * intr.fx + intr.cx) - u_gt
    dv = (yd * intr.fy + intr.cy) - v_gt
    mag = np.sqrt(du * du + dv * dv)
    roi = (
        (uu >= 0.1 * intr.width)
        & (uu <= 0.9 * intr.width)
        & (vv >= 0.1 * intr.height)
        & (vv <= 0.9 * intr.height)
    )
    return FitResult(
        params=sol.x,
        p95_px=float(np.percentile(mag, 95)),
        max_px=float(mag.max()),
        roi80_max_px=float(mag[roi].max()),
    )


def fit_all(intr: CameraIntrinsics) -> Dict[str, FitResult]:
    """Fit all reduced distortion models for one camera."""
    return {model: fit_distortion(intr, model) for model in MODEL_NAMES}


def write_fit_report(fits: Dict[str, FitResult], out: Path) -> Path:
    """Write fit results as ``distortion_fit.json``.

    ``out`` is either the JSON file path itself or a directory (in which
    case ``<out>/distortion_fit.json`` is written).  Schema::

        {
          "<model>": {
            "params": [float, ...],   # reduced-model coefficients
            "p95_px": float,         # residual p95 over the full image grid
            "max_px": float,         # residual max over the full image grid
            "roi80_max_px": float    # residual max over the central 80% ROI
          },
          ...
        }

    Returns the path of the written JSON file.
    """
    out = Path(out)
    if out.suffix != ".json":
        out = out / "distortion_fit.json"
    payload = {
        model: {
            "params": [float(v) for v in fit.params],
            "p95_px": fit.p95_px,
            "max_px": fit.max_px,
            "roi80_max_px": fit.roi80_max_px,
        }
        for model, fit in fits.items()
    }
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=2) + "\n")
    return out
