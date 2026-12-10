#!/bin/bash
# Optional reference baseline (not in the paper, which predates it): KISS-ICP (RA-L 2023) on the same
# KITTI seq 04 raw scans, KITTI odometry layout, with its own KITTI metric. Runs in a separate python image:
#   docker run --rm --cpus=3 -v <data>:/data -v $PWD/docker:/scripts:ro python:3.10-slim bash /scripts/baseline_kiss_icp.sh
# Needs <data>/dl/{2011_09_30_drive_0016_sync.zip,data_odometry_poses.zip,data_odometry_calib.zip}
# (data_odometry_calib.zip: same KITTI S3 mirror, 0.6 MB).
set -e
DATA=${DATA:-/data}; SEQ=04; RAW=2011_09_30_drive_0016
URL=https://s3.eu-central-1.amazonaws.com/avg-kitti
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq && apt-get install -y -qq unzip wget >/dev/null
pip install -q "kiss-icp==${KISS_VERSION:-1.3.0}" pyyaml
K=$DATA/kitti_odom; S=$K/sequences/$SEQ
cd $DATA/dl
[ -s data_odometry_calib.zip ] || wget -q $URL/data_odometry_calib.zip
if [ ! -s $S/velodyne/000270.bin ]; then
  mkdir -p $S/velodyne $K/poses
  unzip -q -o -j data_odometry_poses.zip "dataset/poses/$SEQ.txt" -d $K/poses
  unzip -q -o -j data_odometry_calib.zip "dataset/sequences/$SEQ/calib.txt" "dataset/sequences/$SEQ/times.txt" -d $S
  T=$(mktemp -d); unzip -q -o ${RAW}_sync.zip "2011_09_30/${RAW}_sync/velodyne_points/data/*" -d $T
  for i in $(seq 0 270); do mv $T/2011_09_30/${RAW}_sync/velodyne_points/data/$(printf %010d $i).bin $S/velodyne/$(printf %06d $i).bin; done
  rm -rf $T
fi
export OMP_NUM_THREADS=3
# KISS-ICP default config, with scan deskewing switched on explicitly (constant-velocity deskew)
printf 'data:\n  deskew: true\n' > /tmp/kiss.yaml
mkdir -p $DATA/kiss && cd $DATA/kiss && kiss_icp_pipeline --dataloader kitti --sequence $SEQ --config /tmp/kiss.yaml $K 2>&1 | tail -30
