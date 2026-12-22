#!/bin/bash
# Both sequences of the paper through the unmodified husky_estimator node, fed by rosbag play at real time.
set -eo pipefail
here=$(dirname "$(readlink -f "$0")")
out=${OUT_DIR:-$(mktemp -d)}
read -r -a settings <<< "${SETTINGS:-}"
roscore > "$out/roscore.log" 2>&1 & core=$!
trap 'kill $core 2>/dev/null; wait $core 2>/dev/null || true' EXIT
until rosparam list > /dev/null 2>&1; do sleep 0.5; done
for seq in soap sand; do
  mkdir -p "$out/$seq"
  python3 "$here/make_bag.py" "/data/$seq" "$out/$seq/input.bag"
  "$here/params.sh" "$out/$seq" "${settings[@]}"
  rosrun husky_inekf husky_estimator > "$out/$seq/node.log" 2>&1 & node=$!
  sleep 2
  rosbag play --quiet -d 3 -r "${RATE:-1}" "$out/$seq/input.bag" > "$out/$seq/play.log" 2>&1
  sleep 1
  kill -INT $node; wait $node || true
  echo "[demo] $seq: $(wc -l < "$out/$seq/disturbance.txt") estimates logged"
done
python3 "$here/evaluate.py" "$out/soap/disturbance.txt" "$out/sand/disturbance.txt"
