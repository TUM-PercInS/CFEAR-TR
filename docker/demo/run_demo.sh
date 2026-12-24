#!/bin/bash
# Headless CFEAR-TR demo: teach (mapping) pass, repeat (localization) pass and evaluation, with the unmodified scripts of
# tbv_slam/script/boreas. Ends with "[demo] RESULT: PASS|FAIL" (exit code 0|1).
#
# Expects the Boreas sequences in /rosbags/boreas (see docker/demo/fetch_boreas.py).
#   REF_SEQ    teach sequence (run_localization.sh always uses this one): boreas-2020-11-26-13-58
#   TEST_SEQ   repeat sequence, default boreas-2020-12-01-13-26
#   DEMO_ODOM  1 = also run the mapping pass on TEST_SEQ, to evaluate the odometry on both sequences
#   OUT_DIR    if set, the logs, the estimates and the error files are copied there
set -o pipefail

REF_SEQ="boreas-2020-11-26-13-58"
TEST_SEQ="${TEST_SEQ:-boreas-2020-12-01-13-26}"
DEMO_ODOM="${DEMO_ODOM:-0}"
DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPTS=/colcon_ws/src/CFEAR-TR/tbv_slam/script/boreas
RESULTS=/rosbags/boreas_results
LOGS="$(mktemp -d)"

fail() { echo "[demo] $*"; echo "[demo] RESULT: FAIL"; exit 1; }

for s in "$REF_SEQ" "$TEST_SEQ"; do
  [ -f "/rosbags/boreas/$s/applanix/radar_poses.csv" ] || fail "no data for $s in /rosbags/boreas"
  echo "[demo] $s: $(find "/rosbags/boreas/$s/radar" -maxdepth 1 -name '*.png' | wc -l) radar images"
done

source /opt/ros/jazzy/setup.bash
source /colcon_ws/install/setup.bash
cd "$SCRIPTS" || fail "scripts not found"

# The programs print one line per frame, so their output goes to a file. Their exit status is not used: they sometimes abort
# at exit, after all results are written. The evaluation stops with an error if an estimate is missing for any frame.
maps=("$REF_SEQ")
[ "$DEMO_ODOM" = 1 ] && maps+=("$TEST_SEQ")
for s in "${maps[@]}"; do
  echo "[demo] mapping pass on $s"
  t0=$SECONDS
  bash run_mapping.sh "$s" > "$LOGS/mapping_$s.log" 2>&1
  [ -s "/rosbags/TBV_Eval/boreas/graphs/$s/full_graph.pgh" ] || { tail -20 "$LOGS/mapping_$s.log"; fail "no map"; }
  echo "[demo]   $((SECONDS - t0)) s, $(grep -c 'FOUND LOOP' "$LOGS/mapping_$s.log") loop closures"
done

echo "[demo] localization pass of $TEST_SEQ in the map of $REF_SEQ"
t0=$SECONDS
bash run_localization.sh "$TEST_SEQ" > "$LOGS/localization_$TEST_SEQ.log" 2>&1
[ -s "$RESULTS/localization/$TEST_SEQ.txt" ] || { tail -20 "$LOGS/localization_$TEST_SEQ.log"; fail "no estimates"; }
echo "[demo]   $((SECONDS - t0)) s"
grep -a -E '^"(Filtering|Localization|Odometry|register)"' "$LOGS/localization_$TEST_SEQ.log" | sort -u

echo "[demo] odometry evaluation (pyboreas)"
python3 /pyboreas/pyboreas/eval/odometry.py --pred "$RESULTS/odometry/" --gt /rosbags/boreas/ --radar \
  2>&1 | tee "$LOGS/eval_odometry.log"

echo "[demo] localization evaluation (pyboreas)"
python3 "$DEMO_DIR/check_localization.py" --pred "$RESULTS/localization/" --gt /rosbags/boreas/ --ref_seq "$REF_SEQ" \
  --plot "$RESULTS/localization/plots/" 2>&1 | tee "$LOGS/eval_localization.log"
status=$?

if [ -n "$OUT_DIR" ]; then
  mkdir -p "$OUT_DIR/logs"
  cp "$LOGS"/*.log "$OUT_DIR/logs/"
  cp -r "$RESULTS" "$OUT_DIR/"
fi
exit $status
