#!/bin/bash
# Replay a recorded flight through OpenVINS (PC or Jetson) and record its output.
# usage: replay.sh <run_name> <bag_folder> <config_folder>
# Plays only raw camera + IMU topics (not the recorded /ov_msckf output), at 1x,
# on an isolated ROS domain. Output: ./runs/<run_name>/{out bag, openvins.log, play.log}
# env: RATE (playback speed, default 1.0), CORES (e.g. 0-1, limits OpenVINS CPUs), DOMAIN, OV_BIN
set +u
set -m   # job control: background programs keep SIGINT, so they can be stopped cleanly
NAME=$1; BAG=$2; CFG=$3
OUT=$PWD/runs/$NAME     # results go into ./runs/ of the folder you run from
rm -rf "$OUT"; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source "$HOME/ros2_ws/install/setup.bash"
export ROS_DOMAIN_ID=${DOMAIN:-77} ROS_LOCALHOST_ONLY=1
RATE=${RATE:-1.0}          # playback speed (2.0 = twice real time)
PIN=${CORES:+taskset -c $CORES}   # e.g. CORES=0-1 limits OpenVINS to 2 CPU cores

OV_BIN=${OV_BIN:-$HOME/ros2_ws/install/ov_msckf/lib/ov_msckf/run_subscribe_msckf}
$PIN "$OV_BIN" --ros-args -r __ns:=/ov_msckf -p config_path:="$CFG/estimator_config.yaml" \
  > "$OUT/openvins.log" 2>&1 &
OV=$!
sleep 4
ros2 bag record -s sqlite3 -o "$OUT/out" /ov_msckf/poseimu /ov_msckf/odomimu > "$OUT/record.log" 2>&1 &
REC=$!
sleep 3
ros2 bag play "$BAG" --rate $RATE --topics /camera/left_ir/image_raw /camera/right_ir/image_raw \
  /camera/gyro_accel/sample /camera/left_ir/camera_info /camera/right_ir/camera_info > "$OUT/play.log" 2>&1
sleep 3
kill -INT $REC; wait $REC 2>/dev/null
kill -INT $OV; sleep 2; kill -9 $OV 2>/dev/null; wait $OV 2>/dev/null
echo "$NAME done: $(grep -c 'p_IinG' "$OUT/openvins.log") state prints, out bag: $(du -sh "$OUT/out" | cut -f1)"
