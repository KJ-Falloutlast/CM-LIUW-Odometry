#!/bin/bash
# Headless CM-LIUW-Odometry demo on a synthetic feature-poor tunnel.
#   1. docker/sim_tunnel_bag.py writes tunnel.bag + ground truth (LiDAR, IMU, wheel, UWB)
#   2. cm_liuw_slam runs four times: LIO, LIU (UWB), LIW (wheel), LIUW (UWB + wheel)
#   3. docker/evaluate.py compares each trajectory with the ground truth
# Output directory: $DEMO_OUT (default: a new temporary directory).
# PASS if every mode tracks the whole bag and the full LIUW system has a lower
# absolute RMSE than LiDAR-inertial odometry alone (the paper's main claim).
set -u
set -m   # job control: background jobs get their own process group and default SIGINT
DEMO_DIR="$(cd "$(dirname "$0")" && pwd)"
OUT="${DEMO_OUT:-$(mktemp -d)}"
MODES="${DEMO_MODES:-LIO:false:false LIU:false:true LIW:true:false LIUW:true:true}"
mkdir -p "$OUT"
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /ws/devel/setup.bash

echo "[demo] output directory: $OUT"
if [ ! -f "$OUT/tunnel.bag" ]; then
    echo "[demo] generating synthetic tunnel bag ..."
    python3 "$DEMO_DIR/sim_tunnel_bag.py" "$OUT" || { echo "[demo] RESULT: FAIL (simulation)"; exit 1; }
fi

roscore > "$OUT/roscore.log" 2>&1 &
ROSCORE_PID=$!
sleep 4

EVAL_ARGS=()
for spec in $MODES; do
    IFS=: read -r label wheel uwb <<< "$spec"
    echo "[demo] running $label (use_wheel=$wheel, use_uwb=$uwb) ..."
    rm -f "$OUT/$label.tum"
    roslaunch "$DEMO_DIR/demo.launch" use_wheel:="$wheel" use_uwb:="$uwb" > "$OUT/$label.log" 2>&1 &
    LAUNCH_PID=$!
    python3 "$DEMO_DIR/record_odometry.py" "$OUT/$label.tum" > /dev/null 2>&1 &
    REC_PID=$!
    sleep 8   # node start-up includes a fixed 3 s sleep
    rosbag play -q "$OUT/tunnel.bag"
    sleep 6   # UWB initialisation sleeps 3 s inside the processing loop
    kill -INT "$REC_PID" "$LAUNCH_PID" 2>/dev/null
    wait "$REC_PID" "$LAUNCH_PID" 2>/dev/null
    echo "[demo]   $label: $(wc -l < "$OUT/$label.tum") poses, $(grep -c 'uwb update !' "$OUT/$label.log") UWB updates, $(grep -c 'wheel update !' "$OUT/$label.log") wheel updates, $(grep -c 'stoping uwb update' "$OUT/$label.log") UWB updates gated by distance; $(grep -o 'average time usage: [0-9.]* ms' "$OUT/$label.log" | tail -1)"
    EVAL_ARGS+=("$label=$OUT/$label.tum")
done

kill -INT "$ROSCORE_PID" 2>/dev/null
wait "$ROSCORE_PID" 2>/dev/null

python3 "$DEMO_DIR/evaluate.py" "$OUT/ground_truth.tum" "$OUT/uwb_coverage.txt" "${EVAL_ARGS[@]}"

python3 - "$OUT/metrics.csv" <<'PY'
import csv
import sys

rows = {r["mode"]: r for r in csv.DictReader(open(sys.argv[1]))}
ok = all(r["frames"] and float(r["coverage_s"]) > 80.0 for r in rows.values())
lio, liuw = rows.get("LIO"), rows.get("LIUW")
claim = bool(lio and liuw and lio["rmse"] and liuw["rmse"] and float(liuw["rmse"]) < float(lio["rmse"]))
print("[demo] all modes tracked the whole bag: %s; LIUW RMSE < LIO RMSE: %s" % (ok, claim))
print("[demo] RESULT: %s" % ("PASS" if ok and claim else "FAIL"))
sys.exit(0 if ok and claim else 1)
PY
