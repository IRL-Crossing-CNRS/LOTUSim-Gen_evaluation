#!/usr/bin/env python3
"""usage: px4_tracks.py <run folder>... The flight of a PX4 quadrotor on PX4's own clock, which follows the aerial world, from the log of PX4:
px4_track.csv in the run folder, every 0.1 s, time from arming. Prints the state of its estimator at arming. Needs pyulog and the run's scenario_logs."""
import csv, os, re, sys
from pathlib import Path
import numpy as np
from pyulog import ULog

LOGS = Path(os.environ.get("PX4_LOGS", Path.home() / "PX4-Autopilot/build/px4_sitl_default/rootfs/0/fs/log"))
for run in map(Path, sys.argv[1:]):
    log = Path((run / "run_dir").read_text().strip()) / "px4_sitl_x500_px4_patrol0.log"
    if not log.exists(): continue
    name = re.search(r"fs/log/(\S+\.ulg)", log.read_text(errors="ignore")).group(1)
    u = ULog(str(LOGS / name), message_name_filter_list=["vehicle_local_position", "vehicle_status"])
    get = lambda n: next(d for d in u.data_list if d.name == n).data
    lp, vs = get("vehicle_local_position"), get("vehicle_status")
    arm = int(vs["timestamp"][np.argmax(vs["arming_state"] == 2)])
    t = (lp["timestamp"].astype(np.int64) - arm) / 1e6
    grid = np.arange(0.0, t[-1], 0.1)
    keys = ("x", "y", "z", "vx", "vy", "vz")
    with open(run / "px4_track.csv", "w", newline="") as f:
        w = csv.writer(f); w.writerow(["t_from_arming_s"] + list(keys))
        for row in zip(grid, *(np.interp(grid, t, lp[k]) for k in keys)): w.writerow([f"{v:.3f}" for v in row])
    print(f"{run.name}: arming at {arm / 1e6:.2f} s, height estimate {np.interp(0, t, lp['z']):.2f} m, vertical speed estimate {np.interp(0, t, lp['vz']):.2f} m/s")
