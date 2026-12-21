#!/usr/bin/env python3
"""usage: clock_log.py <out csv>. Wall clock against the simulation clock of both worlds, until killed: the sea runs on one
clock, the aerial vehicles on another, each paced by the wall clock. In the environment of env.sh."""
import signal, subprocess, sys, threading, time

def pump(world, out):
    p = subprocess.Popen(["gz", "topic", "-e", "-t", f"/world/{world}/stats"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    procs.append(p)
    in_sim, sec = False, 0
    for line in p.stdout:
        line = line.strip()
        if line.endswith("{"): in_sim = line.startswith("sim_time"); continue
        if not in_sim: continue
        if line.startswith("sec:"): sec = int(line.split(":")[1])
        elif line.startswith("nsec:"):
            out.write(f"{time.time():.3f},{world},{sec + int(line.split(':')[1]) * 1e-9:.3f}\n"); out.flush(); in_sim = False

procs = []
def stop(*_):
    for p in procs: p.terminate()
    sys.exit(0)
signal.signal(signal.SIGTERM, stop)
out = open(sys.argv[1], "w"); out.write("wall_s,world,sim_s\n")
for w in ("aerialWorld", "energy"): threading.Thread(target=pump, args=(w, out), daemon=True).start()
time.sleep(100000)
