#!/usr/bin/env python3
"""Informative check of Tables II and IV: RMSE against the ORB-SLAM3 curves digitised from the figures.

usage: figure_check.py <name>:<soap folder>:<sand folder> ...     each folder holds pose.txt and vel.txt
The ground truth itself (topic /ZED_ORBSLAM3/camera) is only in the unpublished rosbags. The black curves of
figures/vel_ori_44_57.png (Fig. 3) and figures/disturbance.png (Fig. 6) are read back pixel column by column;
where another curve or the legend hides them there is no sample, so the values are approximate.
"""
import sys

import numpy as np
from PIL import Image

FIGURES = "/data/figures/"
# panel: left, right, top, bottom (pixels), value at top, value at bottom, first usable row
FIG3 = {"yaw": (163, 888, 22, 290, 0.53, -0.5, 0), "pitch": (158, 888, 422, 692, 0.05, -0.0575, 0),
        "roll": (160, 888, 824, 1113, 0.06, -0.02, 0), "vx": (1048, 1761, 22, 290, 1.5, -0.5, 0),
        "vy": (1048, 1761, 422, 690, 0.2, -0.2525, 0), "vz": (1046, 1761, 824, 1092, 0.2, -0.1, 932)}
FIG6 = {"vx": (111, 610, 173, 362, 1.2, -1.22, 0), "vy": (111, 610, 451, 656, 0.5, -0.5, 0),
        "vz": (111, 610, 745, 941, 0.5, -0.57, 0)}
PAPER = {"soap": {"InEKF": "0.098 0.018 0.027 0.155 0.052 0.039", "InEKF w/ DOB": "0.098 0.008 0.015 0.100 0.055 0.036"},
         "sand": {"InEKF": "0.305 0.092 0.140", "InEKF w/ DOB": "0.277 0.087 0.077"}}


def black_curve(image, panel, start, stop):
    left, right, top, bottom, high, low, first = panel
    margin = 4
    part = image[top + margin:bottom - margin, left + margin:right - margin].max(axis=2) < 60
    part[:max(0, first - top - margin)] = False
    columns = np.flatnonzero(part.any(axis=0))
    rows = np.array([np.flatnonzero(part[:, c]).mean() for c in columns])
    return (start + (stop - start) * (columns + margin) / (right - left),
            high + (rows + margin) / (bottom - top) * (low - high))


def estimates(folder, world):
    pose, vel = np.loadtxt(folder + "/pose.txt"), np.loadtxt(folder + "/vel.txt")
    n = min(len(pose), len(vel))
    x, y, z, w = pose[:n, 4:8].T
    v = vel[:n, 1:4] if world else vel[:n, 4:7]
    return pose[:n, 0] - pose[0, 0], {
        "yaw": np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
        "pitch": np.arcsin(2 * (w * y - z * x)),
        "roll": np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)),
        "vx": v[:, 0], "vy": v[:, 1], "vz": v[:, 2]}


def main():
    runs = [a.split(":") for a in sys.argv[1:]]
    for seq, png, panels, span, column in (("soap", "vel_ori_44_57.png", FIG3, (44, 57), 1),
                                           ("sand", "disturbance.png", FIG6, (5, 25), 2)):
        image = np.asarray(Image.open(FIGURES + png).convert("RGB")).astype(int)
        print("%s, %d-%d s, RMSE %s" % (seq, span[0], span[1], " ".join(panels)))
        for name, row in PAPER[seq].items():
            print("  %-34s %s" % ("paper, " + name, row))
        for run in runs:
            t, est = estimates(run[column], world=seq == "sand")
            row = []
            for name, panel in panels.items():
                tk, truth = black_curve(image, panel, *span)
                row.append("%.3f" % np.sqrt(np.mean((np.interp(tk, t, est[name]) - truth) ** 2)))
            print("  %-34s %s" % (run[0], " ".join(row)))


if __name__ == "__main__":
    main()
