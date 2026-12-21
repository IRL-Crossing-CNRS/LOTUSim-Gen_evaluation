#!/usr/bin/env python3
"""Sea-state sweep: for each scenarios/sea_state_force*.json, the launcher's own wave code builds the sea and
the WAM-V (no thrust) drifts in it, in the hydrodynamics solver alone, at the given step.
Without the renderer, because a WAM-V at 0.1 s (the step of the live world) diverges from force 8.
Writes data/<scenario>/{wamv.yaml, waves/wave_rays.csv, csv/wamv0.csv}.
usage, in the environment of env.sh: run_sea_states.py [step_s end_s [scenario pattern]]; another step than 0.05 s goes to data/<scenario>_dt<step>/."""
import csv, json, os, re, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
GENERIC = Path(os.environ.get("GENERIC", Path.home() / "LOTUSim-generic-scenario"))
CORE = Path(os.environ.get("CORE", Path.home() / "lotusim_ws/src/LOTUSim"))
sys.path.insert(0, str(GENERIC / "src/lotusim_sdk"))
from lotusim_sdk.waves import DEFAULTS, build_rays, replace_wave_model, sea_state, strip_current_models, write_rays_csv

DT, TEND = (sys.argv[1], sys.argv[2]) if len(sys.argv) > 2 else ("0.05", "300")
SUFFIX = "" if DT == "0.05" else f"_dt{DT}"  # another step keeps its own data folder
MODEL = CORE / "assets/models/wamv"
COLS = ["t", "x(WAMV)", "y(WAMV)", "z(WAMV)"]


def drop_thrusters(text):
    return re.sub(r"^( *)- model: maneuvering\n(?:(?!\1- )(?:\1 .*)?\n)*", "", text, flags=re.M)


def absolute_mesh(text):
    return re.sub(r"^(\s*mesh:\s*)(\S+)", lambda m: m[1] + str(CORE / "assets/models" / m[2]), text, flags=re.M)


PATTERN = sys.argv[3] if len(sys.argv) > 3 else "sea_state_force*.json"  # wave_sensitivity_*.json for the discretisation study
for cfg in sorted((HERE / "scenarios").glob(PATTERN)):
    out = HERE / "data" / (cfg.stem + SUFFIX)
    (out / "waves").mkdir(parents=True, exist_ok=True); (out / "csv").mkdir(exist_ok=True)
    params = dict(DEFAULTS); params.update(sea_state(json.loads(cfg.read_text())))
    rays = out / "waves" / "wave_rays.csv"
    write_rays_csv(build_rays(params), str(rays))
    text = absolute_mesh(drop_thrusters(strip_current_models((MODEL / "wamv.yaml").read_text())))
    (out / "wamv.yaml").write_text(replace_wave_model(text, str(rays), params.get("depth", 0.0)))
    t0 = time.time()
    r = subprocess.run(["xdyn", str(out / "wamv.yaml"), "--dt", DT, "--tend", TEND, "-o", str(out / "csv/xdyn.csv")],
                       cwd=MODEL, capture_output=True, text=True, env={**os.environ, "LOTUSIM_MODELS_PATH": str(CORE / "assets/models") + "/"})
    full = out / "csv/xdyn.csv"
    if full.exists():  # the solver writes hundreds of columns: keep the motion
        with open(full) as f, open(out / "csv/wamv0.csv", "w", newline="") as g:
            w = csv.writer(g); w.writerow(COLS)
            for row in csv.DictReader(f): w.writerow([row[k] for k in COLS])
        full.unlink()
    (out / "wall_s.txt").write_text(f"{time.time() - t0:.1f}\n")
    print(cfg.stem, "dt", DT, "exit", r.returncode, r.stderr.strip()[-120:], flush=True)
