#!/usr/bin/env python3
"""Compare CM-LIUW-Odometry trajectories with the synthetic ground truth.

Usage: evaluate.py <ground_truth.tum> <uwb_coverage.txt> <label>=<est.tum> [...]

Errors are absolute (no alignment): the estimator's world frame is the UWB anchor
frame, which is also the ground-truth frame (the robot starts at the origin with
identity attitude). Prints a table and writes metrics.csv next to the ground truth.
"""
import os
import sys

import numpy as np


def load(path):
    try:
        data = np.loadtxt(path, ndmin=2)
    except (OSError, ValueError):
        return np.zeros((0, 8))
    return data


def evaluate(gt, est, x_cov):
    if est.shape[0] < 2:
        return None
    pos_gt = np.stack([np.interp(est[:, 0], gt[:, 0], gt[:, k]) for k in (1, 2, 3)], axis=1)
    err = np.linalg.norm(est[:, 1:4] - pos_gt, axis=1)
    in_cov = pos_gt[:, 0] <= x_cov
    gt_len = np.sum(np.linalg.norm(np.diff(gt[:, 1:4], axis=0), axis=1))
    return {
        "frames": est.shape[0],
        "coverage_s": est[-1, 0] - est[0, 0],
        "rmse": float(np.sqrt(np.mean(err ** 2))),
        "rmse_uwb_zone": float(np.sqrt(np.mean(err[in_cov] ** 2))) if in_cov.any() else float("nan"),
        "rmse_beyond": float(np.sqrt(np.mean(err[~in_cov] ** 2))) if (~in_cov).any() else float("nan"),
        "max": float(err.max()),
        "final": float(err[-1]),
        "final_x_err": float(est[-1, 1] - pos_gt[-1, 0]),
        "final_pct": float(100.0 * err[-1] / gt_len),
        "gt_end": float(gt[-1, 0] - gt[0, 0]),
        "gt_len": float(gt_len),
    }


def main():
    gt = load(sys.argv[1])
    with open(sys.argv[2]) as fh:
        x_cov = float(fh.read().strip())
    rows = []
    print("[eval] path %.1f m, UWB coverage up to x = %.1f m (absolute errors, metres)"
          % (np.sum(np.linalg.norm(np.diff(gt[:, 1:4], axis=0), axis=1)), x_cov))
    print("[eval] %-5s %7s %8s %8s %10s %8s %8s %9s %8s"
          % ("mode", "frames", "RMSE", "RMSE_UWB", "RMSE_after", "max", "final", "final_dx", "final_%"))
    for arg in sys.argv[3:]:
        label, path = arg.split("=", 1)
        m = evaluate(gt, load(path), x_cov)
        if m is None:
            print("[eval] %-5s no trajectory" % label)
            rows.append((label, None))
            continue
        print("[eval] %-5s %7d %8.3f %8.3f %10.3f %8.3f %8.3f %9.3f %8.2f"
              % (label, m["frames"], m["rmse"], m["rmse_uwb_zone"], m["rmse_beyond"],
                 m["max"], m["final"], m["final_x_err"], m["final_pct"]))
        rows.append((label, m))
    out = os.path.join(os.path.dirname(os.path.abspath(sys.argv[1])), "metrics.csv")
    keys = ["frames", "coverage_s", "rmse", "rmse_uwb_zone", "rmse_beyond", "max",
            "final", "final_x_err", "final_pct"]
    with open(out, "w") as fh:
        fh.write("mode," + ",".join(keys) + "\n")
        for label, m in rows:
            fh.write(label + "," + ",".join("" if m is None else "%.4f" % m[k] for k in keys) + "\n")
    print("[eval] metrics written to %s" % out)


if __name__ == "__main__":
    main()
