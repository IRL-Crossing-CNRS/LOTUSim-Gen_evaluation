#!/usr/bin/env python3
"""usage: load_sampler.py <out.csv>. Every second, the CPU use and the used memory of the whole machine."""
import sys, time

def cpu():
    v = [int(x) for x in open("/proc/stat").readline().split()[1:]]
    return sum(v), v[3] + v[4]  # total, idle + iowait

mem = lambda: {l.split(":")[0]: int(l.split()[1]) for l in open("/proc/meminfo")}
with open(sys.argv[1], "w") as f:
    f.write("wall_s,cpu_percent,memory_used_gb\n")
    last = cpu()
    while True:
        time.sleep(1.0)
        now, m = cpu(), mem()
        busy = 100.0 * (1 - (now[1] - last[1]) / max(1, now[0] - last[0])); last = now
        f.write(f"{time.time():.1f},{busy:.1f},{(m['MemTotal'] - m['MemAvailable']) / 1048576:.2f}\n"); f.flush()
