#!/bin/bash
# usage: params.sh <output folder> [key:=value ...]   loads the upstream configuration into the parameter server
set -e
out=$1; shift
cfg=/ws/src/husky_inekf/config
for f in settings noise prior; do rosparam load "$cfg/$f.yaml"; done
rosparam set /settings/inekf_pose_filename "$out/pose.txt"
rosparam set /settings/inekf_vel_est_file_name "$out/vel.txt"
rosparam set /settings/inekf_bias_est_file_name "$out/bias.txt"
rosparam set /settings/inekf_disturbance_file_name "$out/disturbance.txt"
rosparam set /settings/inekf_vel_input_file_name "$out/vel_input.txt"
rosparam set /settings/inekf_imu_file_name "$out/imu.txt"
# Eq. (16) of the paper. settings.yaml has enable_cov_adaptation, but husky_system.cpp:58 reads enable_body_vel_est;
# without it wheel_vel_cov_adapt_ is given to the filter (line 130) without having been assigned.
rosparam set /settings/enable_body_vel_est true
for kv in "$@"; do
  key=${kv%%:=*}; value=${kv#*:=}
  case $key in */*) rosparam set "/$key" "$value" ;; *) rosparam set "/settings/$key" "$value" ;; esac
done
