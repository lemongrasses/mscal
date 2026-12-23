#!/bin/bash
# usage: dump_all.sh <threads> <name>...   (one after the other)
R="$(cd "$(dirname "$0")/../.." && pwd)/build/research"; O="${MSCAL_DATASETS:?see docs/datasets.md}"
cd $R; n=$1; shift
for k in "$@"; do
  case $k in
    rig1) p=$O/own/rig_live_20261222/20261222_153555_camera_imu; i=rig_intr; t=rig_target;;
    rig2) p=$O/own/rig_live_20261222_2/20261222_164403_camera_imu; i=rig_intr; t=rig_target;;
    rig3) p=$O/own/rig_live_20261222_3/20261222_165134_camera_imu; i=rig_intr; t=rig_target;;
    euroc_*) p=$O/euroc/calibration_datasets/imu_april; i=${k}_intr; t=euroc_target;;
    tum[234]_*) p=$O/tum_vi/extracted/exported_euroc_1024_16/dataset-calib-imu${k:3:1}_1024_16; i=tumvi_${k#tum?_}_intr; t=tumvi_target;;
    tum_*) p=$O/tum_vi/extracted/exported_euroc_1024_16/dataset-calib-imu1_1024_16; i=tumvi_${k#tum_}_intr; t=tumvi_target;;
  esac
  s=$(date +%s); nice -n 10 ./camimu_tool dump "$p" in/$i.json in/$t.json dump/$k.json $n 2>&1 | tail -1; echo "$k $(( $(date +%s)-s )) s"
done
