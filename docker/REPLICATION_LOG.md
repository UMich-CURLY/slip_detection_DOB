---
venue: IROS
year: 2023
repo: UMich-CURLY__slip_detection_DOB
url: https://github.com/UMich-CURLY/slip_detection_DOB
commit: 9489531
paper: Fully Proprioceptive Slip-Velocity-Aware State Estimation for Mobile Robots via Invariant Kalman Filtering and Disturbance Observer
languages: C++, MATLAB
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/ (fetch_inputs.sh, make_bag.py, params.sh, run_demo.sh, evaluate.py, variants.sh, figure_check.py, replay/)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded from the repository's own git history, 39 MB (IMU and wheel inputs of the paper's two sequences, authors' logs); the README's rosbag folders are empty"
demo: both sequences of the paper (soap, sand hill) replayed with rosbag play through the unmodified husky_estimator node; slip classification compared with Table III
run_command: docker build -t slip_detection_dob . && docker run --rm slip_detection_dob
result: partial
result_detail: "Table III reproduced in 3 of 3 ROS runs: soap accuracy 76.84-76.95 % (paper 77.32), FPR 17.47-17.52 (20.33), FNR 29.03-29.23 (25.60); sand accuracy 65.95-66.07 % (65.76), FPR 56.70-56.78 (59.14), FNR 9.77-10.07 (7.78); Tables II and IV only approximate (ORB-SLAM3 ground truth unpublished, digitised from figures)"
fixes: "filter inputs recovered from git history (commit 139f1c1) because the Google Drive rosbag folders are empty; rosbags rebuilt from the text inputs; enable_body_vel_est set to true (settings.yaml has enable_cov_adaptation, which the code never reads, so the wheel covariance is never assigned); log paths /home/ubuntu/... overridden by parameters; ROS apt source switched to packages.ros.org"
image_size: 2.4 GB
build_minutes: 2
work_minutes: 40
date: "2026-12-22"
---

## Summary

The result is partial: one of the three result tables could be checked properly. The filter was built unmodified on ROS
1 Noetic and run on the recorded IMU and wheel inputs of the two sequences used in the paper. **Table III (slip
classification) is reproduced on both terrains**, within a criterion written before the first build. Tables II and IV
need the ORB-SLAM3 ground truth, which is only in the unpublished rosbags. They were checked approximately, against
curves digitised from the figures: the proposed filter agrees well on soap, less closely on sand, and the baseline of
Table II is not reproduced with the paper's noise values.

## Repository

C++17 ROS 1 package `husky_inekf`: a right-invariant EKF (derived from Hartley's InEKF) with the slip velocity as an
extra state, adaptive wheel covariance (Eq. 16) and a chi-square slip test (Eq. 15). `matlab/` has plotting scripts with
local paths, which also hold the hand-made slip labels. One open issue (#5: the rosbag folders are empty), no answer.

## Steps

1. **Data.** The README's Google Drive folder has two `rosbag` folders, both empty (one video per sequence is there).
   Links given in issues of the lab's sister repositories are also dead (husky_inekf #3: 404; drift #14: "File
   Deleted"). The git history (last version in `139f1c1`) has `data/2022-slip_detection/`, no longer present in
   `c6bcc26`: for `slip_detect7` (soap) and `up_to_hill3` (sand), the sequences named in the MATLAB scripts, it holds
   every IMU and wheel velocity given to the filter (24261 + 1699 and 9043 + 631 rows) and several of the authors'
   output logs.
2. **Criterion**, written at 19:05 before the first build, run or evaluation, and not changed: Table III, labels of
   `soap_theo.m` (0-120 s) and `mars_tingjun.m` (5-25 s), one sample per logged estimate; for both terrains accuracy
   within 3 percentage points of the paper, FPR and FNR within 5 points each, in the end-to-end ROS run.
3. **Configuration.** HEAD's `noise.yaml` equals the noise column of Table I. `settings.yaml` has
   `enable_cov_adaptation: true`, but `husky_system.cpp:58` reads `/settings/enable_body_vel_est` (default false).
   Commit `64aa2e7` used `enable_cov_adaptation` in both files and `c6bcc26` ("final version")
   `enable_body_vel_est` (true) in both; the merge `ecbda22` kept the YAML of one side and the code of the other. Without the key,
   `wheel_vel_cov_adapt_` (`husky_system.hpp:68`) is used at line 130 of `husky_system.cpp` without having been
   assigned. The demo sets the key to true, as Eq. (16) requires.
4. **Build.** `catkin_make -j3` without changes to the sources. The first builds stalled on slow downloads from
   raw.githubusercontent.com (about 100 kB/s); the script now uses compression, a stall limit and retries.
5. **Replay.** `make_bag.py` undoes the node's IMU rotation (the logs are in the body frame) and gives all four wheels
   the logged mean velocity. A second program, `offline_replay`, feeds the same `HuskySystem` class one measurement at a
   time, without ROS timing; it is deterministic (two runs, identical logs).
6. **Evaluator check on the authors' logs.** None of the soap logs in the history gives the paper's soap row (accuracy
   55 to 70 %); the sand log `up_to_hill3_slip_detection` gives 62.83 % / FPR 63.58 / FNR 9.26, near the paper's. These
   logs are older than the final settings (the noise values changed several times), so the evaluator is not strictly
   validated on the authors' final output.
7. **Label difference.** Fig. 4 has no slip bar at 37-40 s (as `plot_data.m`), while `soap_theo.m` has it. Seen after
   the criterion was written and before our first run; the criterion was kept and the other labels are printed as
   informative.

## Result

Table III, end-to-end ROS runs at real time:

| | FPR % | FNR % | Accuracy % |
| --- | --- | --- | --- |
| Soap, paper | 20.33 | 25.60 | 77.32 |
| Soap, ours, ROS run 1 | 17.52 | 29.23 | 76.84 |
| Soap, ours, ROS run 2 | 17.49 | 29.03 | 76.95 |
| Soap, ours, ROS run 3 | 17.47 | 29.09 | 76.93 |
| Soap, deterministic replay | 17.65 | 29.07 | 76.85 |
| Sand, paper | 59.14 | 7.78 | 65.76 |
| Sand, ours, ROS run 1 | 56.78 | 9.79 | 66.07 |
| Sand, ours, ROS run 2 | 56.70 | 10.07 | 65.95 |
| Sand, ours, ROS run 3 | 56.78 | 9.77 | 66.05 |
| Sand, deterministic replay | 56.97 | 9.87 | 65.93 |

With the labels as drawn in Fig. 4, the deterministic replay gives FPR 18.71, FNR 27.00, accuracy 77.53 % on soap.

Output of the published command (run 3):

```
[bag] /tmp/tmp.nYo2Ak2c2N/soap/input.bag: 24261 IMU, 1699 wheel messages, 121.6 s
[demo] soap: 25882 estimates logged
[bag] /tmp/tmp.nYo2Ak2c2N/sand/input.bag: 9043 IMU, 631 wheel messages, 45.3 s
[demo] sand: 9634 estimates logged
[demo] soap: FPR 17.47 % (paper 20.33), FNR 29.09 % (paper 25.60), accuracy 76.93 % (paper 77.32), 25545 samples: PASS
[demo]   informative, labels as drawn in Fig. 4: FPR 18.53 %, FNR 27.01 %, accuracy 77.62 %
[demo] sand: FPR 56.78 % (paper 59.14), FNR 9.77 % (paper 7.78), accuracy 66.05 % (paper 65.76), 4256 samples: PASS
[demo] RESULT: PASS
```

Tables II and IV, **approximate and informative only** (RMSE against the black ORB-SLAM3 curves digitised from
`figures/vel_ori_44_57.png` and `figures/disturbance.png`; rad and m/s; deterministic replay):

| Soap, 44-57 s | yaw | pitch | roll | vx | vy | vz |
| --- | --- | --- | --- | --- | --- | --- |
| Paper, InEKF w/ DOB | 0.098 | 0.008 | 0.015 | 0.100 | 0.055 | 0.036 |
| Ours, DOB | 0.097 | 0.008 | 0.014 | 0.104 | 0.055 | 0.039 |
| Authors' old log, DOB | 0.098 | 0.008 | 0.014 | 0.108 | 0.055 | 0.037 |
| Paper, InEKF | 0.098 | 0.018 | 0.027 | 0.155 | 0.052 | 0.039 |
| Ours, no DOB, wheel std 0.1 (Table I) | 0.211 | 0.069 | 0.031 | 0.222 | 0.073 | 0.041 |
| Ours, no DOB, wheel std 1.0 | 0.108 | 0.020 | 0.016 | 0.158 | 0.052 | 0.038 |
| Authors' old log, baseline | 0.098 | 0.019 | 0.026 | 0.165 | 0.052 | 0.040 |

| Sand, 5-25 s | vx | vy | vz |
| --- | --- | --- | --- |
| Paper, InEKF w/ DOB | 0.277 | 0.087 | 0.077 |
| Ours, DOB | 0.307 | 0.091 | 0.090 |
| Authors' old log, DOB | 0.258 | 0.086 | 0.090 |
| Paper, InEKF | 0.305 | 0.092 | 0.140 |
| Ours, no DOB, wheel std 0.1 (Table I) | 0.334 | 0.099 | 0.148 |
| Ours, no DOB, wheel std 1.0 | 0.339 | 0.092 | 0.099 |
| Authors' old log, baseline | 0.328 | 0.095 | 0.147 |

The observer improves on our baseline with the Table I noise in every column. The repository has no switch for the
baseline: ours sets `disturbance_std` to 0. Table I has a wheel noise of 0.1 m/s, but our soap baseline is closer to the
paper with 1.0, the value in `noise.yaml` when the authors' baseline logs were committed (`7b9ebe8`, `e8f23bf`). The
evidence is mixed: with 1.0 the soap roll (0.016, paper 0.027) and the sand vz (0.099, paper 0.140) do not agree. The
settings of the published baseline are therefore not known. The rows with 1.0 come from extra replays that
`docker/variants.sh` does not run.

Effect of the configuration key: with the shipped settings the output is identical, bit for bit, to a run with a wheel
covariance of zero, whatever `wheel_vel_std` is. The uninitialised matrix happened to be zero in this build; that is not
guaranteed. Here it hardly changes Table III (accuracy 76.85 and 65.85 %).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/UMich-CURLY__slip_detection_DOB.git
cd UMich-CURLY__slip_detection_DOB
docker build -t slip_detection_dob .
docker run --rm slip_detection_dob                      # Table III through ROS, about 3 minutes
docker run --rm slip_detection_dob docker/variants.sh   # deterministic replays, authors' logs, Tables II and IV
```

## Limitations / notes

- The inputs are the authors' text logs of what the filter received, not the original rosbags. The first IMU samples,
  which the node uses before it starts logging, are therefore missing; the first wheel velocity is used for the initial state.
- Tables II and IV could not be computed properly: no ground truth. Digitised curves have gaps where other lines cover them.
  Yaw, pitch and roll of Table IV were not checked (not plotted in the paper).
- The MATLAB scripts were not run: they read the missing rosbags. Their labels and metric were re-implemented in Python.
- The labels are the authors' own hand-made intervals; the paper's exact sampling for Table III is not stated.
- The code reads `settings/rotation_imu_body`; the YAML key is `rotation_body_imu`. The default in the code has the same value.
- The node prints "Filter not running in real-time!" whenever a queue holds more than one message (134 lines in the soap
  run); runs through ROS differ slightly from each other for this reason.
- CPU only (limited to 3 cores); other jobs shared the host.

## Reviewer note (2026-12-22)

- Downgraded from `success` to `partial`. Table III is reproduced in three of three runs with the unmodified filter and the authors' inputs, within limits written before the first build. But it is one of the three result tables. Tables II and IV, which carry the claim that the observer improves the state estimate over the plain InEKF, could not be computed: the ground truth is not public, the curves were digitised, and with the noise values of Table I our baseline is far from the published one (yaw 0.211 against 0.098, vx 0.222 against 0.155). The evaluation is also our own re-implementation, and none of the authors' stored soap logs gives the published soap row with it.
- Checked: the FPR, FNR and accuracy values of the three runs; the paper's values of Tables II and III; `settings.yaml:54` has `enable_cov_adaptation`, while `husky_system.cpp:58` reads `enable_body_vel_est`.
- The observer does improve every column over our baseline, and the proposed filter agrees with Table II within 0.004 on the digitised curves. This points in the direction of the paper, but only as an approximation.
