#!/usr/bin/env python3
"""Reference navigation block against robot_localization's EKF, same mission.

Each argument is a run directory holding the scenario log (csv/ of the
recorder) and nav_error.csv (record_navigation_error.py). Prints, per run:
the estimation error of the navigation output against the ground truth, the
distance of the true hull to the path while on it, and to the final point
during the last 80 s (station keeping).

    python3 navigation_swap.py ../runs/r1_reference_s1 ... ../runs/r1_ekf_s1 ...
"""

import argparse
import csv
import math
from pathlib import Path

import numpy as np


def nav_errors(path):
    r = list(csv.DictReader(open(path)))
    a = np.array([[float(x[k]) for k in ("wall_s", "x", "y", "yaw", "x_true", "y_true", "yaw_true")] for x in r])
    pos = np.hypot(a[:, 1] - a[:, 4], a[:, 2] - a[:, 5])
    dyaw = np.degrees(np.angle(np.exp(1j * (a[:, 3] - a[:, 6]))))
    return a, pos, dyaw


def path_error(run, agent):
    rows = list(csv.DictReader(open(Path(run, "csv", f"{agent}.csv"))))
    legs = [int(r["target_waypoint_idx"]) for r in rows if r["target_waypoint_idx"]]
    last, out = max(legs), []
    for r in rows:
        if r["target_waypoint_idx"] and (int(r["target_waypoint_idx"]) < last or float(r["distance_to_target_m"]) > 3.0):
            out.append(float(r["cross_track_error_m"]))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--agent", default="wamv_xdyn0")
    ap.add_argument("--east", type=float, default=50.0)
    ap.add_argument("--north", type=float, default=0.0)
    args = ap.parse_args()
    print(f"{'run':24s} {'pos err rms':>11s} {'yaw err rms':>11s} {'path mean':>9s} {'path max':>8s} {'hold mean':>9s} {'hold max':>8s}")
    for run in args.runs:
        a, pos, dyaw = nav_errors(Path(run, "nav_error.csv"))
        p = path_error(run, args.agent)
        tail = a[:, 0] >= a[-1, 0] - 80.0
        hold = np.hypot(a[tail, 4] - args.east, a[tail, 5] - args.north)
        print(f"{Path(run).name:24s} {math.sqrt(np.mean(pos**2)):10.2f}m {math.sqrt(np.mean(dyaw**2)):9.2f}deg "
              f"{p.mean():8.2f}m {p.max():7.2f}m {hold.mean():8.2f}m {hold.max():7.2f}m")


if __name__ == "__main__":
    main()
