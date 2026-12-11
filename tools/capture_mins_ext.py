#!/usr/bin/env python3
"""Extract MINS extrinsic-estimate time series from a recorded /tf bag.

MINS `subscribe` mode exposes no state files and no ext topics; its
ROS2Publisher::publish_tf() broadcasts the live extrinsic estimates as
/tf transforms `imu -> camN / lidarN` (PoseJPL state converted to a
Hamilton parent->child transform). This tool converts such a recording
(by default one made with `ros2 bag record ... /tf ...`) into the
per-sensor text series Task 11 parses:

    outputs/<seg>/mins/<sensor>_ext_est.txt   columns:
        time tx ty tz qx qy qz qw

Timestamps are the ROS message header stamps (bag time, i.e. exposure-time
axis of the run). Replayed vehicle /tf (child base_link) and MINS clone
frames (cN) are ignored. No ext covariance is available in subscribe mode
(std series are not produced).

Usage:
    python3 tools/capture_mins_ext.py <recorded_bag_dir> -o <out_dir> \
        [--sensors cam0 cam1 lidar0]
"""

from __future__ import annotations

import argparse
import struct
import sqlite3
import sys
from collections import defaultdict
from pathlib import Path

# /tf is tf2_msgs/msg/TFMessage: unbounded sequence of TransformStamped.
# CDR little-endian: 4-byte encapsulation, sequence length, then per element:
#   header{ Time stamp (int32 sec, uint32 nanosec), string frame_id,
#           string child_frame_id }, Transform{Vector3 translation,
#           Quaternion rotation}. Strings are 4-byte length + bytes padded
# to a 4-byte boundary. Padding after translation/rotation is 4 bytes total
# alignment padding; we skip 32 bytes for the transform block.
CDR_SKIP_TRANSFORM = 32


def _aligned_read_string(data: bytes, pos: int) -> tuple[str, int]:
    ln = struct.unpack_from("<I", data, pos)[0]
    pos += 4
    s = data[pos : pos + ln]
    pos += ln
    if ln % 4:
        pos += 4 - ln % 4
    return s.decode(errors="replace").rstrip("\x00"), pos


def parse_tf_message(data: bytes) -> list[dict]:
    """Parse one serialized TFMessage into a list of transform dicts."""
    out = []
    pos = 4  # encapsulation header
    n = struct.unpack_from("<I", data, pos)[0]
    pos += 4
    for _ in range(n):
        sec, nanosec = struct.unpack_from("<iI", data, pos)
        pos += 8
        _frame_id, pos = _aligned_read_string(data, pos)
        child, pos = _aligned_read_string(data, pos)
        # doubles align to 8 bytes relative to the CDR body origin (index 4)
        if (pos - 4) % 8:
            pos += 4
        tx, ty, tz, qx, qy, qz, qw = struct.unpack_from("<ddddddd", data, pos)
        pos += 56
        out.append(
            {
                "t": sec + nanosec * 1e-9,
                "child": child,
                "trans": (tx, ty, tz),
                "quat_xyzw": (qx, qy, qz, qw),
            }
        )
    return out


def extract(bag_dir: Path, sensors: list[str]) -> dict[str, list[tuple]]:
    db_files = sorted(bag_dir.glob("*.db3"))
    if not db_files:
        raise SystemExit(f"no .db3 files in {bag_dir}")
    series: dict[str, list[tuple]] = defaultdict(list)
    want = set(sensors)
    for db_file in db_files:
        db = sqlite3.connect(str(db_file))
        rows = db.execute(
            "SELECT m.data FROM topics t JOIN messages m ON m.topic_id = t.id "
            "WHERE t.name = '/tf'"
        ).fetchall()
        for (data,) in rows:
            for tr in parse_tf_message(bytes(data)):
                if tr["child"] in want:
                    series[tr["child"]].append(
                        (tr["t"], *tr["trans"], *tr["quat_xyzw"])
                    )
        db.close()
    for s in series:
        series[s].sort(key=lambda row: row[0])
    return series


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("bag", type=Path, help="ros2 bag record output directory")
    ap.add_argument("-o", "--out", type=Path, required=True)
    ap.add_argument(
        "--sensors",
        nargs="+",
        default=["cam0", "cam1", "lidar0"],
        help="child_frame_ids to extract (default: cam0 cam1 lidar0)",
    )
    args = ap.parse_args()

    series = extract(args.bag, args.sensors)
    if not series:
        print("no matching transforms found", file=sys.stderr)
        return 2
    args.out.mkdir(parents=True, exist_ok=True)
    for sensor, rows in series.items():
        out = args.out / f"{sensor}_ext_est.txt"
        with out.open("w") as f:
            f.write("# time tx ty tz qx qy qz qw  (MINS ext estimate via /tf)\n")
            for row in rows:
                f.write(" ".join(f"{v:.9f}" for v in row) + "\n")
        print(f"{out}: {len(rows)} rows")
    missing = [s for s in args.sensors if s not in series]
    if missing:
        print(f"WARNING: no data for {missing}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
