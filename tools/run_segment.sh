#!/usr/bin/env bash
# One-command segment driver (plan Task 13):
#   IMU frame check -> dual config generation -> MINS subscribe + bag play
#   (parallel, /tf captured) -> iKalibr solve -> dual result parsing -> comparison
#   report.
#
# Usage:
#   tools/run_segment.sh data/hg_data_<seg>_....mcap
#
# Outputs (all under outputs/<seg>/ plus reports/):
#   reports/<seg>_imu_frame_check.md   Task 4 IMU validation
#   configs/<seg>/mins/...             Task 9 MINS config
#   configs/<seg>/ikalibr/...          Task 8 iKalibr config
#   outputs/<seg>/mins/                subscribe log, /tf recording, ext series
#   outputs/<seg>/ikalibr/              solver output (ikalibr_param.yaml)
#   outputs/<seg>/results_{mins,ikalibr}.yaml   Task 11 unified results
#   reports/<seg>_v1_poc.md             Task 12 comparison report
#
# Notes:
# * iKalibr failing to produce ikalibr_param.yaml is NOT fatal — on weakly
#   excited segments its rotation-init gate throws (Task 7 blocker); the
#   report then renders the iKalibr columns as N/A. A MINS failure IS fatal.
# * the /tf recording dir is the script's own regenerable artifact and is
#   removed before each rerun (ros2 bag record cannot append to an existing
#   bag dir; leftover db3 files would otherwise be merged into the parse).

set -euo pipefail

BAG="${1:?usage: tools/run_segment.sh data/hg_data_<seg>_....mcap}"
BAG="$(readlink -f "$BAG")"
[ -f "$BAG" ] || { echo "no such bag: $BAG" >&2; exit 1; }

# segment id from the mcap filename: hg_data_<seg>_...
if ! [[ "$(basename "$BAG")" =~ hg_data_([0-9]+)_ ]]; then
    echo "cannot parse a segment id from $(basename "$BAG")" >&2
    exit 1
fi
SEG="${BASH_REMATCH[1]}"

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO"

CALIB_DIR="$REPO/calib/calibration/sensing"
OUT="$REPO/outputs/$SEG"
MINSD="$OUT/mins"
IKD="$OUT/ikalibr"
IK_TIMEOUT="${IK_TIMEOUT:-3600}"

echo "=== [run_segment] segment $SEG  bag: $BAG"

# ---------------------------------------------------------------- IMU check
echo "--- [1/7] IMU frame validation"
python3 tools/validate_imu_frame.py "$BAG" -o reports/

# ------------------------------------------------------------ config generation
echo "--- [2/7] generating MINS + iKalibr configs"
python3 - <<PY
from pathlib import Path
from tools.gen_mins_config import generate
from tools.gen_ikalibr_config import generate as gen_ik
mcap = Path("$BAG")
calib = Path("$CALIB_DIR")
print("MINS:", generate(mcap, calib, Path("configs")))
print("iKalibr:", gen_ik(mcap, calib, Path("configs")))
PY

# ------------------------------------------------------------- MINS run chain
echo "--- [3/7] MINS subscribe + bag play (parallel, /tf recorded)"
# colcon's setup.bash references unbound vars (COLCON_TRACE); relax -u for it
set +u
source "$REPO/install/setup.bash"
set -u
mkdir -p "$MINSD"
rm -rf "$MINSD/ext_topics"          # script's own regenerable artifact (see header)

ros2 run mins subscribe "configs/$SEG/mins/config.yaml" \
    > "$MINSD/subscribe.log" 2>&1 &
SUB_PID=$!
# on a mid-stage failure, take down BOTH background processes (an orphaned
# recorder keeps the bag dir open and blocks the next run's ext_topics cleanup)
trap 'kill -INT "${REC_PID:-}" "${SUB_PID:-}" 2>/dev/null || true; pkill -INT -P "${SUB_PID:-}" 2>/dev/null || true' ERR

ros2 bag record -o "$MINSD/ext_topics" /tf /mins/imu/pose /mins/imu/odom \
    > "$MINSD/record.log" 2>&1 &
REC_PID=$!

sleep 3                                # let subscribers connect before play
ros2 bag play "$BAG" > "$MINSD/play.log" 2>&1

# play finished: stop the recorder first (SIGINT lets rosbag2 finalize
# metadata), then the estimator.  `ros2 run`'s python wrapper does not
# forward SIGINT to the node, so signal the whole process tree and
# escalate to TERM if the graceful window passes.
kill -INT "$REC_PID" 2>/dev/null || true
wait "$REC_PID" || true
kill -INT "$SUB_PID" 2>/dev/null || true
pkill -INT -P "$SUB_PID" 2>/dev/null || true
for _ in $(seq 1 10); do
    kill -0 "$SUB_PID" 2>/dev/null || break
    sleep 1
done
kill -TERM "$SUB_PID" 2>/dev/null || true
pkill -TERM -P "$SUB_PID" 2>/dev/null || true
if ! wait "$SUB_PID"; then
    echo "MINS subscribe exited with an error — see $MINSD/subscribe.log" >&2
    exit 1
fi
trap - ERR

echo "--- [4/7] extracting MINS ext series from the /tf recording"
python3 tools/capture_mins_ext.py "$MINSD/ext_topics" -o "$MINSD" \
    --sensors cam0 cam1 lidar0

# --------------------------------------------------------------- iKalibr run
echo "--- [5/7] iKalibr solve (timeout ${IK_TIMEOUT}s)"
mkdir -p "$IKD"
timeout "$IK_TIMEOUT" xvfb-run -a \
    ros2 run ikalibr ikalibr_prog --ros-args \
    -p config_path:="$REPO/configs/$SEG/ikalibr/ikalibr-config.yaml" \
    > "$IKD/run.log" 2>&1 || true
# NOTE: the solver's catch-all main() returns 0 even when it throws (upstream
# behavior), so success must be judged by the param file, not the exit code.
if [ -f "$IKD/ikalibr_param.yaml" ]; then
    echo "iKalibr finished (ikalibr_param.yaml produced)"
else
    echo "WARNING: iKalibr produced no ikalibr_param.yaml — weak excitation"
    echo "is a known blocker on some segments (Task 7); the report will show N/A."
    echo "log: $IKD/run.log"
fi

# --------------------------------------------------------------- result parsing
echo "--- [6/7] unified result parsing"
python3 tools/parse_results.py --seg "$SEG" --tool mins

if [ -f "$IKD/ikalibr_param.yaml" ]; then
    python3 tools/parse_results.py --seg "$SEG" --tool ikalibr
else
    echo "no ikalibr_param.yaml — skipping iKalibr parsing"
fi

# ------------------------------------------------------------- compare report
echo "--- [7/7] comparison report"
python3 tools/compare_results.py --seg "$SEG"

echo "=== [run_segment] done: outputs/$SEG/ + reports/${SEG}_v1_poc.md"
