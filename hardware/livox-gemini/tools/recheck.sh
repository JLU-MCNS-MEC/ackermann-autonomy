#!/usr/bin/env bash
# Run only on copies. The original solve and timing scripts write into their input folders.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
data="$(realpath "${1:?Supply the original captures directory}")"
out="$(mktemp -d)"
echo "Outputs: $out"
cd "$root"
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cp -a "$data/a4-20261213-1943.ZB2haW" "$out/a4"
python3 camera/calibrate_a4.py solve "$out/a4" --square-x-mm 29.75 --square-y-mm 29.75 \
    --rgb-window-half-s 0.45 --validation pose-05 pose-06 > "$out/solve.json"
result="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["output"])' "$out/solve.json")"
cmp "$result/lidar-to-rgb.json" calibration/2026-12-13/rig/initial-plane-fit.json
for run in motion-01 motion-02; do
    cp -a "$data/sync-rgb-20261213-2007/$run" "$out/$run"
    python3 camera/measure_sync_offset.py "$out/$run"
    cmp "$out/$run/measured-time-offset.json" "calibration/2026-12-13/timing/$run.json"
done
python3 tools/verify.py
echo "Exact match for plane fit and both trajectory estimates."
