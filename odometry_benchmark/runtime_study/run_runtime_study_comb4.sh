#!/usr/bin/env bash
# Per-stage runtime with the YOLO11n Combination 4 detector (RESULTS.md), one job at a time on an idle machine:
# stage-timed original localization script (timed_GNSS_percentage_comb4.py, GNSS 0 %) with FastReg, FAST-LIO2 and
# Faster-LIO odometry. Odometry times come from each method's own timer (outputs/<method>/).
cd "$(dirname "$0")"
export PYTHONIOENCODING=utf-8 MPL_BACKEND=Agg GNSS_PERCENTAGE=0 GNSS_SEED=0
export POLE_MODEL=D:/Odometry/odometry_benchmark/models/yolo11n_comb4_final.pt
export BAG_PATH=D:/Odometry/odometry_benchmark/bag_full/2024-02-28-12-59-51.bag
PY=D:/Odometry/venv/Scripts/python
log() { echo "$(date +%T) $*"; }
for M in fastreg_run fastlio2 fasterlio; do
  log "[comb4 localization $M] start"
  INCREMENTAL_NAV_CSV=D:/Odometry/odometry_benchmark/outputs/csv/incremental_navigation_results_$M.csv \
  STAGE_TIMING_OUT=out/stage_comb4_$M.json $PY -u timed_GNSS_percentage_comb4.py > out/localization_comb4_$M.log 2>&1 \
    && log "[comb4 localization $M] $(tr -d '\r\n ' < out/stage_comb4_$M.json | cut -c1-300)" \
    || log "[comb4 localization $M] FAILED - see out/localization_comb4_$M.log"
done
log "[runtime-study comb4] done"
