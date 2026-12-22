#!/bin/bash
# Fetch the recorded filter inputs and the authors' own logs of the paper's sequences from the git history.
# usage: fetch_inputs.sh <destination>
set -euo pipefail
dest=$1
raw=https://raw.githubusercontent.com/UMich-CURLY/slip_detection_DOB
last=139f1c11682f1e4f430a8c4b8794d7275486c357   # last version of the data (removed later in c6bcc26)
aug=e8f23bf39e9e25a17e94bd39b63865825a78bad9    # soap slip-detection log, overwritten later by another recording
get() {
  mkdir -p "$(dirname "$dest/$3")"
  curl -fsSL --compressed --speed-limit 5000 --speed-time 20 --retry 8 --retry-delay 2 "$raw/$1/data/2022-slip_detection/$2" -o "$dest/$3"
}
for f in wheel_imu wheel_vel_input; do
  get "$last" "slip_detect7_vis_paper/$f.txt" "soap/$f.txt"
  get "$last" "up_to_hill3/$f.txt" "sand/$f.txt"
done
get "$aug" slip_detect7_slip_detection/wheel_disturbance_est.txt authors/soap_disturbance.txt
get "$last" up_to_hill3_slip_detection/wheel_disturbance_est.txt authors/sand_disturbance.txt
for s in soap:slip_detect7:dob soap:slip_detect7_no_disturbance:baseline \
         sand:up_to_hill3:dob sand:up_to_hill3_no_disturbance:baseline; do
  IFS=: read -r seq dir kind <<< "$s"
  get "$last" "$dir/wheel_vel_est.txt" "authors/${seq}_${kind}/vel.txt"
  get "$last" "$dir/inekf_wheel_vel.txt" "authors/${seq}_${kind}/pose.txt"
done
cd "$dest"
md5sum -c - <<'SUMS'
72ac693479cd7fe39f191c94a064b6be  soap/wheel_imu.txt
7431d8a22882734293f0a1f1aae20ca0  soap/wheel_vel_input.txt
ffb9729e8875b78341ab7e6fe3da16d5  sand/wheel_imu.txt
cafbdfa0e47afaaa3e9958f8cd13d856  sand/wheel_vel_input.txt
SUMS
