#!/bin/bash
# Prepare KITTI odometry sequence 04 in the layout of CT-ICP's KITTI_raw dataset:
#   $DATA/kitti_raw/04/frames/frame_0000.ply ...  and  $DATA/kitti_raw/04/04.txt (ground truth, KITTI format)
# KITTI odometry seq 04 == KITTI raw 2011_09_30_drive_0016_sync, frames 0..270 (271 scans).
# Public KITTI S3 mirror, no account needed (~1.14 GB): the raw drive zip (1.13 GB) + data_odometry_poses.zip (1.3 MB).
# Zips already present in $DATA/dl/ are reused.
set -e
DATA=${DATA:-/data}
SEQ=04
RAW=2011_09_30_drive_0016
URL=https://s3.eu-central-1.amazonaws.com/avg-kitti
OUT=$DATA/kitti_raw/$SEQ
if [ -s "$OUT/frames/frame_0270.ply" ] && [ -s "$OUT/$SEQ.txt" ]; then echo "[prepare] $OUT ready"; exit 0; fi
mkdir -p $DATA/dl $OUT
cd $DATA/dl
for f in data_odometry_poses.zip raw_data/$RAW/${RAW}_sync.zip; do
  b=$(basename $f)
  if [ ! -s $b ]; then echo "[prepare] downloading $b"; wget -q -c $URL/$f -O $b.part && mv $b.part $b; fi
done
echo "[prepare] extracting"
unzip -q -o -j data_odometry_poses.zip "dataset/poses/$SEQ.txt" -d $OUT
TMP=$(mktemp -d)
unzip -q -o ${RAW}_sync.zip "2011_09_30/${RAW}_sync/velodyne_points/data/*" -d $TMP
V=$TMP/2011_09_30/${RAW}_sync/velodyne_points/data
n=$(wc -l < $OUT/$SEQ.txt)
mkdir -p $TMP/seq
for i in $(seq 0 $((n-1))); do mv $V/$(printf %010d $i).bin $TMP/seq/$(printf %06d $i).bin; done
python3 /ct_icp/docker/kitti_bin_to_ply.py $TMP/seq $OUT/frames
rm -rf $TMP
echo "[prepare] seq $SEQ: $(ls $OUT/frames | wc -l) PLY frames, $(wc -l < $OUT/$SEQ.txt) GT poses"
