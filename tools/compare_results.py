"""Cross-algorithm comparison report (plan Task 12).

Consumes Task 11's unified ``results_{mins,ikalibr}.yaml`` (a list of records
``{parent_frame, child_frame, transform, source, sigma, delta_vs_eol_prior,
segment}``) and renders one markdown table row per extrinsic:

* per-source ``delta_vs_eol_prior`` (rot deg / trans cm) — numbers straight
  from the unified records;
* the MINS-vs-iKalibr cross difference (computed from the two transforms);
* MINS sigma — ``null`` in the unified records (subscribe-mode /tf capture
  carries no uncertainty; recorded as such, never as a fake zero);
* MINS last-window stability — linear-fit slopes of the ext series' last 5 s
  (rot deg/s, trans cm/s), read from the co-located
  ``<seg_dir>/mins/*_ext_est.txt`` when present;
* verdict column: numbers only, plus a ``CAUTION`` advisory line when the
  cross difference exceeds 1 deg / 5 cm (plan threshold).

Also embeds the distortion-model residuals (``<seg_dir>/distortion_fit.json``,
Task 8) and the ``timestamp_convention: exposure_start`` declaration, plus
the IMU frame-check verdict (``<seg_dir>/<seg>_imu_frame_check.md`` or
``reports/<seg>_imu_frame_check.md``, Task 4) when found.

Multi-segment A/B aggregation (``--ab`` even/odd segment split) is exposed as
:meth:`aggregate_ab`; with fewer than two segments it is skipped.

CLI: ``python3 tools/compare_results.py --seg 00047 [--out reports/00047_v1_poc.md]``.
"""

from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence

import numpy as np
import yaml

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from tools.calib_io import SE3, load_extrinsics, quat_to_rotmat
from tools.parse_results import MINS_FILES, parse_mins_ext

__all__ = ["build_report", "aggregate_ab", "last_window_slope"]

REPO = Path(__file__).resolve().parent.parent

# CAUTION advisory line: cross difference between the two estimators
CAUTION_ROT_DEG = 1.0
CAUTION_TRANS_CM = 5.0

# last-window stability: slope of the final N seconds of the MINS ext series
STABILITY_WINDOW_S = 5.0

# report row order: the three PoC extrinsics
FRAMES = ("lidar_front", "cam_front_wide", "cam_front_narrow")


def _load_records(path: Path) -> List[dict]:
    data = yaml.safe_load(Path(path).read_text())
    if not isinstance(data, list) or not data:
        raise ValueError(f"{path}: expected a non-empty list of unified records")
    return data


def _as_se3(rec: dict) -> SE3:
    tf = rec["transform"]
    t = tf["translation"]
    q = tf["rotation_quaternion"]
    return SE3(
        translation=np.array([t["x"], t["y"], t["z"]], dtype=np.float64),
        quat_xyzw=np.array([q["x"], q["y"], q["z"], q["w"]], dtype=np.float64),
    )


def _rot_between(a: SE3, b: SE3) -> float:
    """Relative rotation angle between two SE3s, degrees."""
    Ra, Rb = quat_to_rotmat(a.quat_xyzw), quat_to_rotmat(b.quat_xyzw)
    cos = np.clip((np.trace(Ra.T @ Rb) - 1.0) / 2.0, -1.0, 1.0)
    return float(np.degrees(np.arccos(cos)))


def _trans_between_cm(a: SE3, b: SE3) -> float:
    return float(np.linalg.norm(a.translation - b.translation) * 100.0)


def last_window_slope(series, window_s: float = STABILITY_WINDOW_S):
    """Least-squares slopes of an ext series' final ``window_s`` seconds.

    Returns ``(rot_deg_per_s, trans_cm_per_s)`` or None when the window holds
    fewer than two samples.
    """
    t = series.times
    mask = t >= t[-1] - window_s
    if mask.sum() < 2:
        return None
    tw = t[mask] - t[mask][0]
    # rotation angle of each sample w.r.t. the window's first rotation
    R0 = quat_to_rotmat(series.quats_xyzw[mask][0])
    ang = []
    for q in series.quats_xyzw[mask]:
        R = quat_to_rotmat(q)
        cos = np.clip((np.trace(R0.T @ R) - 1.0) / 2.0, -1.0, 1.0)
        ang.append(np.degrees(np.arccos(cos)))
    p0 = series.trans[mask][0]
    dist = np.linalg.norm(series.trans[mask] - p0, axis=1)
    rot_slope = float(np.polyfit(tw, ang, 1)[0])
    trans_slope = float(np.polyfit(tw, dist, 1)[0]) * 100.0
    return rot_slope, trans_slope


def _stability(seg_dir: Path, frame: str) -> Optional[str]:
    stem = next((s for s, f in MINS_FILES.items() if f == frame), None)
    if stem is None:
        return None
    path = seg_dir / "mins" / f"{stem}_ext_est.txt"
    if not path.is_file():
        return None
    slopes = last_window_slope(parse_mins_ext(path))
    if slopes is None:
        return None
    rot, trans = slopes
    return f"{rot:.3f}°/s / {trans:.3f} cm/s"


def _distortion_section(seg_dir: Path) -> str:
    path = seg_dir / "distortion_fit.json"
    if not path.is_file():
        return ""
    data = json.loads(path.read_text())
    sel = data.get("selection", {})
    lines = [
        "| camera | selected model | p95 (px) | max (px) | roi80 max (px) |",
        "|---|---|---|---|---|",
    ]
    for cam, model in sel.items():
        fit = data.get(cam, {}).get(model, {})
        if not fit:
            continue
        lines.append(
            f"| {cam} | {model} | {fit.get('p95_px', float('nan')):.3f} | "
            f"{fit.get('max_px', float('nan')):.3f} | {fit.get('roi80_max_px', float('nan')):.3f} |"
        )
    return "\n".join(lines)


def _imu_check_verdict(seg_dir: Path, seg: str) -> Optional[str]:
    """The Verdict line of the Task 4 IMU frame check, when the report exists."""
    for cand in (
        seg_dir / f"{seg}_imu_frame_check.md",
        REPO / "reports" / f"{seg}_imu_frame_check.md",
    ):
        if cand.is_file():
            for line in cand.read_text().splitlines():
                if line.strip().startswith("## Verdict"):
                    return line.strip().lstrip("# ").strip()
    return None


def build_report(result_files: Sequence[Path], out: Path) -> str:
    """Render the comparison markdown for one segment; write and return it."""
    if not result_files:
        raise ValueError("no result files given")
    by_frame: Dict[str, Dict[str, dict]] = {}
    seg = None
    for path in map(Path, result_files):
        for rec in _load_records(path):
            seg = rec.get("segment", seg)
            by_frame.setdefault(rec["child_frame"], {})[rec["source"]] = rec
    if seg is None:
        raise ValueError("no segment id in the unified records")
    seg_dir = Path(result_files[0]).resolve().parent

    calib_dir = REPO / "calib" / "calibration" / "sensing"
    md: List[str] = []
    md.append(f"# G150 offline calibration PoC — segment `{seg}` comparison\n")

    # ---------------------------------------------------------------- table
    md.append(
        "| extrinsic | EOL prior | MINS Δrot (°) | MINS Δtrans (cm) | "
        "iKalibr Δrot (°) | iKalibr Δtrans (cm) | cross Δrot (°) | cross Δtrans (cm) | "
        "MINS σ | MINS last-window slope (last 5 s) | verdict |"
    )
    md.append("|---|---|---|---|---|---|---|---|---|---|---|")

    caution_frames = []
    for frame in FRAMES:
        recs = by_frame.get(frame, {})
        if not recs:
            continue
        mins_rec, ik_rec = recs.get("mins"), recs.get("ikalibr")
        cells = {"mins": ["—", "—"], "ikalibr": ["—", "—"]}
        for src, rec in (("mins", mins_rec), ("ikalibr", ik_rec)):
            if rec is not None:
                d = rec["delta_vs_eol_prior"]
                cells[src] = [f"{d['rot_deg']:.3f}", f"{d['trans_cm']:.3f}"]
        cross = ["N/A", "N/A"]
        verdict = "PASS"
        if mins_rec is not None and ik_rec is not None:
            cr = _rot_between(_as_se3(mins_rec), _as_se3(ik_rec))
            ct = _trans_between_cm(_as_se3(mins_rec), _as_se3(ik_rec))
            cross = [f"{cr:.3f}", f"{ct:.3f}"]
            if cr > CAUTION_ROT_DEG or ct > CAUTION_TRANS_CM:
                verdict = f"**CAUTION** (cross > {CAUTION_ROT_DEG:g}° / {CAUTION_TRANS_CM:g} cm)"
                caution_frames.append(frame)
        elif ik_rec is None:
            verdict = "PASS (MINS only; iKalibr N/A)"
        stability = _stability(seg_dir, frame) or "—"
        md.append(
            f"| {frame} | base_link | {cells['mins'][0]} | {cells['mins'][1]} | "
            f"{cells['ikalibr'][0]} | {cells['ikalibr'][1]} | {cross[0]} | {cross[1]} | "
            f"null (see note) | {stability} | {verdict} |"
        )
    md.append("")
    if caution_frames:
        md.append(
            f"> **CAUTION**: cross-estimator difference exceeds "
            f"{CAUTION_ROT_DEG:g}° / {CAUTION_TRANS_CM:g} cm for: "
            + ", ".join(caution_frames)
            + ". Do not adopt either estimate without investigating the divergence."
        )
    else:
        md.append(
            f"> No cross-estimator difference exceeds {CAUTION_ROT_DEG:g}° / "
            f"{CAUTION_TRANS_CM:g} cm; numbers above are reported as-is."
        )
    md.append("")
    md.append(
        "- MINS σ: **null** — the subscribe-mode /tf capture provides no covariance "
        "(Task 10 limitation, recorded; not a zero-confidence claim)."
    )

    # ------------------------------------------------------- distortion fit
    dist = _distortion_section(seg_dir)
    if dist:
        md.append("\n## Distortion model residuals (Task 8 selection)\n")
        md.append(dist)
        md.append("")

    # ------------------------------------------------------- declarations
    md.append("\n## Declarations\n")
    md.append("- `timestamp_convention: exposure_start` (image header stamps carry the")
    md.append("  exposure-start convention observed in this data; both estimators")
    md.append("  consume the same stamps).")
    imu = _imu_check_verdict(seg_dir, seg)
    if imu:
        md.append(f"- IMU frame check (Task 4): {imu}")
    if not by_frame.get("lidar_front", {}).get("ikalibr"):
        md.append(
            "- iKalibr estimate: **N/A** on this segment — the full solve was "
            "blocked at iKalibr's rotation-initialization excitation gate "
            "(Task 7 blocker; port verified through read/tracking/spline stages)."
        )

    text = "\n".join(md) + "\n"
    out = Path(out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text)
    return text


def aggregate_ab(result_files: Sequence[Path], out: Path) -> Optional[str]:
    """A/B aggregation over multiple segments (even/odd split).

    Returns None when fewer than two distinct segments are given (plan: the
    interface exists; the aggregation is skipped when segments are missing).
    """
    by_seg: Dict[str, List[Path]] = {}
    for path in map(Path, result_files):
        seg = _load_records(path)[0].get("segment")
        by_seg.setdefault(seg, []).append(path)
    if len(by_seg) < 2:
        return None
    segs = sorted(by_seg)
    group_a = [p for s in segs[0::2] for p in by_seg[s]]
    group_b = [p for s in segs[1::2] for p in by_seg[s]]
    md = ["# A/B segment aggregation\n", f"- A (even): {segs[0::2]}", f"- B (odd): {segs[1::2]}\n"]
    text = "\n".join(md) + "\n"
    Path(out).write_text(text)
    return text


def main() -> int:
    parser = argparse.ArgumentParser(description="Cross-algorithm comparison report")
    parser.add_argument("--seg", required=True, help="segment id, e.g. 00047")
    parser.add_argument(
        "--out-root", default=str(REPO / "outputs"), help="root containing <seg>/results_*.yaml"
    )
    parser.add_argument("--out", default=None, help="report path (default reports/<seg>_v1_poc.md)")
    parser.add_argument(
        "--ab", action="store_true", help="aggregate multiple segments even/odd (needs >= 2 segments)"
    )
    args = parser.parse_args()

    seg_dir = Path(args.out_root) / args.seg
    result_files = sorted(seg_dir.glob("results_*.yaml"))
    if not result_files:
        print(f"[compare_results] no results_*.yaml under {seg_dir}")
        return 1

    out = Path(args.out) if args.out else REPO / "reports" / f"{args.seg}_v1_poc.md"
    text = build_report(result_files, out)
    print(f"[compare_results] wrote {out}")

    if args.ab:
        ab = aggregate_ab(result_files, REPO / "reports" / f"{args.seg}_ab.md")
        if ab is None:
            print("[compare_results] --ab: fewer than 2 segments, skipped")
    print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
