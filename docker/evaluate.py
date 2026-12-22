#!/usr/bin/env python3
"""Slip classification (Table III) from a disturbance log written by the filter.

usage: evaluate.py <soap log> <sand log>     prints FPR, FNR, accuracy and [demo] RESULT
Labels: the hand-made intervals in matlab/soap_theo.m and matlab/mars_tingjun.m (1-based, inclusive).
"""
import sys

import numpy as np

SEQUENCES = {
    "soap": {
        "span": (0.0, 120.0, 12000),
        "slip": [(667, 1293), (2593, 3247), (4594, 5514), (6947, 7914), (9501, 10580),
                 (1687, 2120), (3700, 4040), (6040, 6454), (8507, 8847)],
        "paper": (20.33, 25.60, 77.32)},
    "sand": {
        "span": (5.0, 25.0, 2000),
        "slip": [(230, 680), (1190, 1710)],
        "paper": (59.14, 7.78, 65.76)},
}
TOL_ACC, TOL_RATE = 3.0, 5.0


def load(path):
    with open(path) as f:
        delimiter = "," if "," in f.readline() else None
    return np.loadtxt(path, delimiter=delimiter)


def rates(path, seq, without=()):
    """FPR, FNR, accuracy in percent and the number of samples inside the label window."""
    log = load(path)
    start, stop, n = SEQUENCES[seq]["span"]
    label = np.zeros(n, bool)
    for first, last in SEQUENCES[seq]["slip"]:
        label[first - 1:last] = (first, last) not in without
    t = log[:, 0] - log[0, 0]
    inside = (t >= start) & (t <= stop)
    truth = label[np.rint((t[inside] - start) / (stop - start) * (n - 1)).astype(int)]
    found = log[inside, 5] == 1
    fp, tn = np.sum(found & ~truth), np.sum(~found & ~truth)
    fn, tp = np.sum(~found & truth), np.sum(found & truth)
    return 100 * fp / (fp + tn), 100 * fn / (fn + tp), 100 * (tp + tn) / len(truth), len(truth)


def main():
    ok = True
    for seq, path in zip(("soap", "sand"), sys.argv[1:3]):
        fpr, fnr, acc, n = rates(path, seq)
        p = SEQUENCES[seq]["paper"]
        good = abs(acc - p[2]) <= TOL_ACC and abs(fpr - p[0]) <= TOL_RATE and abs(fnr - p[1]) <= TOL_RATE
        ok = ok and good
        print("[demo] %s: FPR %.2f %% (paper %.2f), FNR %.2f %% (paper %.2f), accuracy %.2f %% (paper %.2f), "
              "%d samples: %s" % (seq, fpr, p[0], fnr, p[1], acc, p[2], n, "PASS" if good else "FAIL"))
        if seq == "soap":  # Fig. 4 and matlab/plot_data.m do not have the interval at 37-40 s
            print("[demo]   informative, labels as drawn in Fig. 4: FPR %.2f %%, FNR %.2f %%, accuracy %.2f %%"
                  % rates(path, seq, without=((3700, 4040),))[:3])
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
