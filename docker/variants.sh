#!/bin/bash
# Deterministic replays (no bag timing) with several settings, and the authors' own logs, on Table III.
set -eo pipefail
here=$(dirname "$(readlink -f "$0")")
out=${OUT_DIR:-$(mktemp -d)}
roscore > "$out/roscore.log" 2>&1 & core=$!
trap 'kill $core 2>/dev/null; wait $core 2>/dev/null || true' EXIT
until rosparam list > /dev/null 2>&1; do sleep 0.5; done
run() {
  local name=$1; shift
  for seq in soap sand; do
    mkdir -p "$out/$name/$seq"
    "$here/params.sh" "$out/$name/$seq" "$@"
    rosrun slip_replay offline_replay "/data/$seq/wheel_imu.txt" "/data/$seq/wheel_vel_input.txt" \
      > "$out/$name/$seq/node.log" 2>&1
  done
  echo "== $name: $*"
  python3 "$here/evaluate.py" "$out/$name/soap/disturbance.txt" "$out/$name/sand/disturbance.txt" || true
}
echo "== authors' own logs from the git history"
python3 "$here/evaluate.py" /data/authors/soap_disturbance.txt /data/authors/sand_disturbance.txt || true
echo "== authors' own logs: matlab/disturbance.txt of HEAD for soap"
python3 "$here/evaluate.py" /data/authors/head_disturbance.txt /data/authors/sand_disturbance.txt || true
run paper
run shipped_config enable_body_vel_est:=false
run no_dob noise/disturbance_std:=0.0
echo "== informative: Tables II and IV against the ORB-SLAM3 curves digitised from Figs. 3 and 6"
a=/data/authors
python3 "$here/figure_check.py" "authors' log, baseline:$a/soap_baseline:$a/sand_baseline" \
  "authors' log, DOB:$a/soap_dob:$a/sand_dob" "ours, no DOB:$out/no_dob/soap:$out/no_dob/sand" \
  "ours, DOB:$out/paper/soap:$out/paper/sand"
