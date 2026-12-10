#!/bin/bash
# CT-ICP demo: KITTI odometry sequence 04 (raw, un-motion-corrected scans = the paper's "KITTI-raw" setting).
# 1) prepare the data (download + convert, see prepare_kitti04.sh), 2) run run_odometry with the driving
# profile, 3) read the KITTI metrics written by the repository (MEAN_RPE = KITTI relative translation error, %)
# and compare to the paper (Table I, KITTI-raw seq 04: 0.43 %, 65 ms/scan single thread).
set -o pipefail
DATA=${DATA:-/data}; THREADS=${THREADS:-1}; MAX_RTE=${MAX_RTE:-1.0}
export DATA OMP_NUM_THREADS=${OMP_NUM_THREADS:-$THREADS}
/ct_icp/docker/prepare_kitti04.sh || { echo "[demo] RESULT: FAIL (data preparation)"; exit 1; }
mkdir -p $DATA/out
CFG=$DATA/out/kitti_raw_04.yaml
sed "s/__THREADS__/$THREADS/; s#/data/#$DATA/#g" /ct_icp/docker/kitti_raw_04.yaml.in > $CFG
echo "[demo] run_odometry on KITTI seq 04 (ceres threads: $THREADS, CPUs visible: $(getconf _NPROCESSORS_ONLN))"
start=$(date +%s.%N)
/opt/ct_icp/install/CT_ICP/bin/run_odometry -c $CFG 2>&1 | tee $DATA/out/run_odometry.log | grep -v "^I[0-9]" | tail -30
rc=$?
end=$(date +%s.%N)
echo "[demo] run_odometry exit code $rc, wall time $(python3 -c "print(round($end-$start,1))") s"
python3 /ct_icp/docker/eval_kitti_rte.py $DATA/out/KITTI_raw_04.PLY $DATA/kitti_raw/04/04.txt || true
python3 /ct_icp/docker/check_metrics.py $DATA/out/metrics.yaml 04 $MAX_RTE
