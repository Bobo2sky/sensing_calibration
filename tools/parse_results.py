"""Unified result parsing for MINS / iKalibr outputs (plan Task 11).

Parses one estimator's extrinsic output into the shared ``SE3`` of
``tools.calib_io`` and writes the unified results YAML consumed by Task 12's
compare report:

* MINS (subscribe-mode /tf capture): ``outputs/<seg>/mins/{cam0,cam1,
  lidar0}_ext_est.txt`` — whitespace rows ``time tx ty tz qx qy qz qw`` under a
  ``#``-comment header.  No sigma columns exist in this capture mode (the
  plan's ``+ 7 sigma columns`` assumption holds only for the offline dump
  format), so ``MinsExtSeries.sigmas`` is None and the unified ``sigma``
  record is null.
* iKalibr: ``outputs/<seg>/ikalibr/ikalibr_param.yaml`` — cereal YAML written
  by ``CalibParamManager::Save``.  Exact layout (verified empirically by
  serializing a ``CalibParamManager`` through the ported library): root
  ``CalibParam`` -> ``EXTRI`` with per-topic maps serialized as lists of
  ``{key, value}`` items; ``Sophus::SO3d`` as ``qx/qy/qz/qw``;
  ``Eigen::Vector3d`` as ``r0c0/r1c0/r2c0``.

Direction conventions (resolved by the prior round-trip tests in
``tests/tools/test_parse_results.py``):

* MINS: the /tf values are bit-identical to the EOL priors in the first
  sample, so the est direction is the same ``T_base_link_sensor`` the EOL
  extrinsics YAML stores — no JPL inversion, no quaternion reorder (MINS's
  internal PoseJPL inverse is already undone by the /tf broadcast).
* iKalibr: ``SO3_CmToBr``/``POS_CmInBr`` ("Cm in Br") is
  ``T_reference_sensor``; with the PoC's IMU == base_link identity,
  Br == base_link — again the same direction as the EOL prior.

The unified record schema (calib-yaml compatible, plan Global Constraints):

    parent_frame: base_link
    child_frame: <sensor frame>
    transform: {translation{x,y,z}, rotation_quaternion{x,y,z,w}}
    source: mins|ikalibr
    sigma: null        # neither output format carries uncertainty
    delta_vs_eol_prior: {rot_deg, trans_cm}
    segment: <seg>

CLI: ``python3 tools/parse_results.py --seg 00047 --tool mins|ikalibr``.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import yaml

# direct-script invocation (python3 tools/parse_results.py): make the repo
# root importable so `tools.calib_io` resolves the same way it does in pytest
if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from tools.calib_io import SE3, quat_to_rotmat

__all__ = [
    "MinsExtSeries",
    "parse_mins_ext",
    "parse_ikalibr",
    "unify",
    "MINS_FILES",
    "TOPIC_TO_FRAME",
]

# MINS output file stem -> sensor frame (cam0 = front_wide, cam1 = front_narrow,
# per the MINS camera indexing order in gen_mins_config.py).
MINS_FILES = {
    "cam0": "cam_front_wide",
    "cam1": "cam_front_narrow",
    "lidar0": "lidar_front",
}

# iKalibr EXTRI topic key -> sensor frame (the PoC's three extrinsics).
TOPIC_TO_FRAME = {
    "/sensing/camera/front_wide/image_compressed": "cam_front_wide",
    "/sensing/camera/front_narrow/image_compressed": "cam_front_narrow",
    "/sensing/lidar/front/pointcloud_raw": "lidar_front",
}

REPO = Path(__file__).resolve().parent.parent


@dataclass
class MinsExtSeries:
    """One MINS ``*_ext_est.txt`` time series (see module docstring)."""

    times: np.ndarray  # (N,) seconds
    quats_xyzw: np.ndarray  # (N, 4)
    trans: np.ndarray  # (N, 3)
    # subscribe-mode /tf capture carries no sigma columns; None, not zeros,
    # so consumers never mistake "no data" for "confident zero".
    sigmas: Optional[np.ndarray] = None


def parse_mins_ext(path: Path) -> MinsExtSeries:
    """Parse one MINS ext-estimate text file (``time tx ty tz qx qy qz qw``)."""
    rows = []
    for line in Path(path).read_text().splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        rows.append([float(v) for v in line.split()])
    if not rows:
        raise ValueError(f"{path}: no data rows")
    data = np.asarray(rows, dtype=np.float64)
    if data.shape[1] != 8:
        raise ValueError(f"{path}: expected 8 columns (time tx ty tz qx qy qz qw), got {data.shape[1]}")
    return MinsExtSeries(
        times=data[:, 0],
        trans=data[:, 1:4],
        quats_xyzw=data[:, 4:8],
        sigmas=None,
    )


def _map_items(node) -> Dict[str, dict]:
    """cereal map layout: a list of ``{key, value}`` items (or an empty map)."""
    if not node:
        return {}
    return {item["key"]: item["value"] for item in node}


def parse_ikalibr(path: Path) -> Dict[str, SE3]:
    """Parse ``ikalibr_param.yaml`` into ``{sensor frame: T_base_link_sensor}``.

    IMU/map entries (``SO3_BiToBr``) are skipped — the PoC estimates the three
    non-IMU extrinsics only (the reference IMU is base_link by definition).
    """
    root = yaml.safe_load(Path(path).read_text())
    param = root.get("CalibParam", root)
    try:
        extri = param["EXTRI"]
    except KeyError as e:
        raise ValueError(f"{path}: no EXTRI section") from e

    so3 = {
        prefix: _map_items(extri[f"SO3_{prefix}"])
        for prefix in ("LkToBr", "CmToBr")
    }
    pos = {
        prefix: _map_items(extri[f"POS_{name}InBr"])
        for prefix, name in (("LkToBr", "Lk"), ("CmToBr", "Cm"))
    }

    est: Dict[str, SE3] = {}
    for prefix, topics in so3.items():
        for topic, quat in topics.items():
            frame = TOPIC_TO_FRAME.get(topic)
            if frame is None:
                continue  # not one of the PoC's sensors
            p = pos[prefix][topic]
            est[frame] = SE3(
                translation=np.array([p["r0c0"], p["r1c0"], p["r2c0"]], dtype=np.float64),
                quat_xyzw=np.array([quat["qx"], quat["qy"], quat["qz"], quat["qw"]], dtype=np.float64),
            )
    return est


def _delta(est: SE3, prior: SE3) -> Dict[str, float]:
    """Rotation (deg) and translation (cm) of est vs the EOL prior."""
    R = quat_to_rotmat(est.quat_xyzw)
    R0 = quat_to_rotmat(prior.quat_xyzw)
    # relative rotation R_est^T R_prior: angle = arccos((trace - 1) / 2)
    cos_angle = np.clip((np.trace(R.T @ R0) - 1.0) / 2.0, -1.0, 1.0)
    rot_deg = float(np.degrees(np.arccos(cos_angle)))
    trans_cm = float(np.linalg.norm(
        np.asarray(est.translation) - np.asarray(prior.translation)
    ) * 100.0)
    return {"rot_deg": rot_deg, "trans_cm": trans_cm}


def unify(
    seg: str,
    source: str,
    estimates: Dict[str, SE3],
    calib_dir: Path,
    out_path: Path,
) -> List[dict]:
    """Write the unified results YAML for one source; return the records.

    ``estimates`` maps sensor frame -> final ``T_base_link_sensor`` estimate
    (for MINS the caller passes the last row of each series).  ``calib_dir``
    supplies the EOL priors for ``delta_vs_eol_prior``.
    """
    records = []
    for frame, se in estimates.items():
        prior = _load_prior(calib_dir, frame)
        records.append(
            {
                "parent_frame": "base_link",
                "child_frame": frame,
                "transform": {
                    "translation": {
                        "x": float(se.translation[0]),
                        "y": float(se.translation[1]),
                        "z": float(se.translation[2]),
                    },
                    "rotation_quaternion": {
                        "x": float(se.quat_xyzw[0]),
                        "y": float(se.quat_xyzw[1]),
                        "z": float(se.quat_xyzw[2]),
                        "w": float(se.quat_xyzw[3]),
                    },
                },
                "source": source,
                "sigma": None,  # neither output format carries uncertainty
                "delta_vs_eol_prior": _delta(se, prior),
                "segment": str(seg),
            }
        )
    out_path = Path(out_path)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(yaml.safe_dump(records, sort_keys=False))
    return records


def _load_prior(calib_dir: Path, frame: str) -> SE3:
    # local import to avoid a cycle at module import time (none today, but
    # keeps the import graph flat if calib_io grows)
    from tools.calib_io import load_extrinsics

    return load_extrinsics(calib_dir, frame)


# ---------------------------------------------------------------------- CLI

def main() -> int:
    parser = argparse.ArgumentParser(description="Parse MINS/iKalibr ext results into the unified schema")
    parser.add_argument("--seg", required=True, help="segment id, e.g. 00047")
    parser.add_argument("--tool", required=True, choices=("mins", "ikalibr"))
    parser.add_argument("--calib-dir", default=str(REPO / "calib" / "calibration" / "sensing"))
    parser.add_argument("--out-root", default=str(REPO / "outputs"))
    args = parser.parse_args()

    calib_dir = Path(args.calib_dir)
    out_root = Path(args.out_root)

    if args.tool == "mins":
        estimates = {}
        for stem, frame in MINS_FILES.items():
            path = out_root / args.seg / "mins" / f"{stem}_ext_est.txt"
            if not path.is_file():
                print(f"[parse_results] missing MINS ext file: {path}")
                return 1
            series = parse_mins_ext(path)
            # final row of the series = the estimator's last estimate
            estimates[frame] = SE3(
                translation=series.trans[-1], quat_xyzw=series.quats_xyzw[-1]
            )
        out = out_root / args.seg / "results_mins.yaml"
    else:
        path = out_root / args.seg / "ikalibr" / "ikalibr_param.yaml"
        if not path.is_file():
            print(
                f"[parse_results] missing iKalibr param file: {path}\n"
                "(Task 7 blocker: the 00047 full solve never ran — excitation "
                "gate; rerun on a stronger segment to produce one)"
            )
            return 1
        estimates = parse_ikalibr(path)
        out = out_root / args.seg / "results_ikalibr.yaml"

    records = unify(args.seg, args.tool, estimates, calib_dir, out)
    for rec in records:
        d = rec["delta_vs_eol_prior"]
        print(
            f"[parse_results] {rec['child_frame']}: "
            f"delta_vs_eol_prior rot {d['rot_deg']:.3f} deg, trans {d['trans_cm']:.3f} cm"
        )
    print(f"[parse_results] wrote {out} ({len(records)} frames)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
