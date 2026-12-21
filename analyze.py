#!/usr/bin/env python3
"""From data/ to every number and figure of the evaluation.

Writes results/*.csv, results/numbers.json, results/numbers.tex (one LaTeX macro per number) and
results/eval_render.pdf. With EXPORT_DIR set, also copies numbers.tex and the figure there. Three repeats per condition: means and standard deviations."""
import csv, json, math, os, sys
from pathlib import Path
import numpy as np
import matplotlib
from navigation_swap import nav_errors, path_error
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
DATA, RES = HERE / "data", HERE / "results"
FIG = RES
RES.mkdir(exist_ok=True)
NUM = {}
INK, BLUE, ORANGE, GRID, MUTED = "#1f2328", "#2a78d6", "#eb6834", "#e2e6e9", "#5b6470"
# LaTeX typesets the labels, so that the figures embed Type 1 fonts only.
plt.rcParams.update({"text.usetex": True, "text.latex.preamble": r"\usepackage{mathptmx}", "font.family": "serif",
                     "font.size": 8, "legend.fontsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7,
                     "axes.edgecolor": MUTED, "axes.linewidth": 0.6, "xtick.color": MUTED, "ytick.color": MUTED,
                     "lines.linewidth": 1.2})
REPEATS = (1, 2, 3)
RACETRACK = np.array([[307.5, -29.5], [-307.5, -29.5], [-307.5, 30.5], [307.5, 30.5], [307.5, -29.5]])  # the patrol of the PX4 quadrotor, east and north
T95 = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776}  # Student t, two-sided 95 %, by number of repeats


def table(path):
    rows = list(csv.DictReader(open(path)))
    return {k: np.array([float(r[k]) if r[k] not in ("", None) else np.nan for r in rows]) for k in rows[0]
            if k in ("sim_time_s", "target_x", "target_y", "pos_x", "pos_y", "pos_z", "t", "hull_up", "rendered_up", "a", "psi", "omega", "k",
                     "phase", "orient_x", "orient_y", "orient_z", "orient_w", "pair_s", "latency_s", "cross_track_error_m")}


def save(name, header, rows):
    with open(RES / name, "w", newline="") as f:
        w = csv.writer(f); w.writerow(header); w.writerows(rows)


def pm(values, digits):
    """Mean and spread of the repeats, as printed in the tables."""
    return f"{np.mean(values):.{digits}f} $\\pm$ {np.std(values, ddof=1):.{digits}f}"


def hull_vs_water(d):
    """Heave of a drifting WAM-V against the water at its position: (wavelength of the main component, std ratio, correlation)."""
    r = table(d / "waves" / "wave_rays.csv"); x = list(csv.DictReader(open(d / "csv" / "wamv0.csv")))
    t = np.array([float(l["t"]) for l in x]); m = t >= 30  # the hull has settled
    north, east, up = (np.array([float(l[k]) for l in x])[m] for k in ("x(WAMV)", "y(WAMV)", "z(WAMV)"))
    up = -up; t = t[m]  # NED
    ph = np.outer(north, r["k"] * np.cos(r["psi"])) + np.outer(east, r["k"] * np.sin(r["psi"])) - np.outer(t, r["omega"]) + r["phase"]
    eta = (r["a"] * np.sin(ph)).sum(axis=1)
    return 2 * math.pi / r["k"][np.argmax(r["a"])], up.std() / eta.std(), float(np.corrcoef(up, eta)[0, 1]), len(r["a"]), float(np.max(r["a"] * r["k"]))


def wave_sensitivity():
    """Discretisation of the sea: the same weather drawn with fewer or more components, against the solver's cost."""
    rows = []
    for d in sorted(DATA.glob("wave_sensitivity_force*")):
        if not (d / "csv" / "wamv0.csv").exists(): continue
        b, n = d.name.split("_")[2], d.name.split("_")[3]
        _, ratio, corr, comps, _ = hull_vs_water(d)
        rows.append([b, n, comps, round(ratio, 3), round(corr, 4), float((d / "wall_s.txt").read_text())])
    if rows:
        save("wave_sensitivity.csv", ["force", "frequencies_x_directions", "components", "heave_std_over_water_std", "correlation", "solver_wall_s_for_300_s"], rows)
        NUM["sens"] = {f"{r[0]}_{r[1]}_{k}": v for r in rows for k, v in (("components", r[2]), ("corr", f"{r[4]:.3f}"), ("wall", f"{r[5]:.0f}"))}


def sea_states():
    """Heave of a drifting WAM-V against the water at its position, from the wave list of the run; steepness of the sea."""
    rows = []
    for b in range(1, 13):
        d = DATA / f"sea_state_force{b:02d}"
        if not (d / "csv" / "wamv0.csv").exists(): continue
        wl, ratio, corr, _, ka = hull_vs_water(d)
        rows.append([b, round(float(wl), 1), round(float(ratio), 2), round(corr, 3), round(ka, 3)])
    if not rows: return
    save("sea_states.csv", ["force", "main_wavelength_m", "heave_std_over_water_std", "correlation", "max_component_steepness_ka"], rows)
    NUM["sea_states"] = {"from_force_5_min_correlation": min(r[3] for r in rows if r[0] >= 5), "max_steepness": max(r[4] for r in rows)}
    diverged = [b for b in range(1, 13) if diverged_at_large_step(b)]
    if diverged: NUM["sea_states"]["first_diverged_force"] = min(diverged)


def diverged_at_large_step(b):
    """The run at 0.1 s stopped early or left the sea."""
    f = DATA / f"sea_state_force{b:02d}_dt0.1" / "csv" / "wamv0.csv"
    if not f.exists(): return False
    r = list(csv.DictReader(open(f)))
    return not r or float(r[-1]["t"]) < 299 or max(abs(float(l["z(WAMV)"])) for l in r) > 50


def components(path):
    r = table(path)
    return np.c_[r["a"], r["psi"], r["omega"], r["k"], r["phase"]]


def multi_domain():
    """Q1. Motion of each domain before and after the change of weather; the waves of the repeats compared."""
    t_change, ramp = 140.0, 30.0
    def heave(s, m): return float(s["pos_z"][m].std())
    def drift(s, m): return float(np.hypot(*(np.polyfit(s["sim_time_s"][m], s[k][m], 1)[0] for k in ("pos_x", "pos_y"))))
    def lean(s, m):
        # The quadrotor flies along x and the wind blows along y: its lean across the track holds it against the wind.
        x, y, z, w = (s[k][m] for k in ("orient_x", "orient_y", "orient_z", "orient_w"))
        return float(np.abs(np.degrees(np.arctan2(2 * (y * z - w * x), 1 - 2 * (x * x + y * y))).mean()))
    runs = [DATA / f"multidomain_weather_change_r{r}" for r in REPEATS]
    runs = [d for d in runs if (d / "csv").exists()]
    if not runs: return
    # The response of each domain, over the seas of several seeds once they have run, otherwise over the repeats.
    seeds = [d for d in [runs[0]] + [DATA / f"multidomain_seed{s}_r1" for s in (1, 3, 4)] if (d / "csv").exists()]
    over = seeds if len(seeds) > 1 else runs
    out, rows = {}, []
    for name, key, v, digits in (("x500_px4_patrol0", "lean", lean, 1), ("wamv_xdyn0", "heave", heave, 2), ("mine_drift0", "drift", drift, 3)):
        before, after = [], []
        for d in over:
            s = table(d / "csv" / f"{name}.csv")
            before.append(v(s, (s["sim_time_s"] > 105) & (s["sim_time_s"] < t_change)))  # the quadrotor has armed at 60 s and climbed
            after.append(v(s, s["sim_time_s"] > t_change + ramp + 10))
        out[f"{key}_before"], out[f"{key}_after"] = pm(before, digits), pm(after, digits)
        out[f"{key}_before_mean"], out[f"{key}_after_mean"] = f"{np.mean(before):.{digits}f}", f"{np.mean(after):.{digits}f}"
        rows.append([key, before, after])
    save("multi_domain.csv", ["measure", "before_per_repeat", "after_per_repeat"], rows)
    # The wind the quadrotor feels: its drag is linear in the wind, so the tangent of its lean follows the recorded wind (m/s, forces 3 and 6).
    lean_before, lean_after = [np.mean(r) for r in rows[0][1:]]
    out["lean_ratio"] = f"{math.tan(math.radians(lean_after)) / math.tan(math.radians(lean_before)):.2f}"
    out["wind_ratio"] = f"{12.3 / 4.4:.2f}"
    NUM["multi"] = out
    # Execution: how far the repeats' trajectories drift apart, per vehicle.
    for name, key in (("x500_px4_patrol0", "aerial"), ("wamv_xdyn0", "surface"), ("mine_drift0", "underwater")):
        pos = repeat_tracks(runs, name)
        out[f"spread_{key}_m"] = f"{max(np.linalg.norm(p - pos[0], axis=1).max() for p in pos[1:]):.2f}"
        out[f"path_{key}_m"] = f"{path_difference(pos):.2f}"
    NUM["multi"] = out
    lists = [components(d / "waves" / "wave_rays.csv") for d in runs]
    NUM["repeat"] = {"identical": sum(x.shape == lists[0].shape and np.array_equal(x, lists[0]) for x in lists[1:]), "total": len(lists) - 1}


def images():
    """Q2. Hull and water drawn under it, logged by the renderer; each image against its nearest pose."""
    fig, axs = plt.subplots(2, 1, figsize=(3.4, 2.6), sharex=True, sharey=True); done, rows, panels = 0, [], {}
    for name in ("images_native_sea", "images_separate_seas", "images_shared_sea"):
        corr, rms = [], []
        for r in REPEATS:
            f = DATA / f"{name}_r{r}" / "probes.csv"
            if not f.exists(): continue
            p = table(f); m = p["t"] > 20; t = p["t"][m]
            h, w = p["hull_up"][m] - p["hull_up"][m].mean(), p["rendered_up"][m] - p["rendered_up"][m].mean()
            corr.append(float(np.corrcoef(h, w)[0, 1])); rms.append(float(np.sqrt(np.mean((h - w)**2))))
            rows.append([name, r, round(corr[-1], 3), round(rms[-1], 3), round(float(h.std()), 3)])
            if r == 1: panels[name] = (t, h, w)
        if corr: NUM[name] = {"correlation": pm(corr, 2), "corr": f"{np.mean(corr):.2f}", "rms_m": pm(rms, 2)}
    if rows: save("images.csv", ["condition", "repeat", "correlation", "rms_m", "heave_std_m"], rows)
    for ax, name, title in zip(axs, ("images_native_sea", "images_shared_sea"),
                               ("(a) native ocean", "(b) shared environment")):
        if name not in panels: continue
        t, h, w = panels[name]; s = (t >= 150) & (t <= 200)
        ax.plot(t[s] - 150, h[s], color=INK, lw=1.0, label="vehicle heave (solver)")
        ax.plot(t[s] - 150, w[s], color=BLUE, lw=1.0, ls=(0, (3, 1.5)), label="water elevation under the vehicle (renderer)")
        ax.set_title(title, fontsize=7, loc="left", pad=2); ax.set_ylabel("height (m)")
        ax.text(1.0, 1.0, f"correlation {NUM[name]['correlation'].split(' ')[0]}, RMS difference {NUM[name]['rms_m'].split(' ')[0]} m",
                transform=ax.transAxes, ha="right", va="bottom", fontsize=6.5, color=MUTED)
        ax.grid(True, color=GRID, lw=0.5); ax.set_axisbelow(True)
        for sp in ("top", "right"): ax.spines[sp].set_visible(False)
        done += 1
    if done == 2:
        axs[1].set_xlabel("time (s)"); h, l = axs[0].get_legend_handles_labels()
        fig.legend(h, l, loc="upper center", ncol=1, frameon=False); fig.tight_layout(pad=0.2, h_pad=0.5, rect=(0, 0, 1, 0.88)); fig.savefig(FIG / "eval_render.pdf")
    plt.close(fig)
    pairs = [table(DATA / f"images_shared_sea_r{r}" / "image_pairs.csv")["pair_s"] for r in REPEATS if (DATA / f"images_shared_sea_r{r}" / "image_pairs.csv").exists()]
    if pairs: NUM["pairing"] = {"images": sum(len(p) for p in pairs), "max_s": round(float(max(np.abs(p).max() for p in pairs)), 2)}
    lat = [table(f)["latency_s"] for f in DATA.glob("images_shared*_r*/image_pairs.csv") if "latency_s" in open(f).readline() and sum(1 for _ in open(f)) > 1]
    if lat:
        lat = np.concatenate(lat); NUM["pairing"]["latency_mean_s"] = f"{lat.mean():.2f}"; NUM["pairing"]["latency_max_s"] = f"{lat.max():.2f}"


def render_error():
    """Why the rendered water differs from the exact sum of the components: left-out components, a smoothing, a delay, the rest."""
    rows = []
    for r in REPEATS:
        d = DATA / f"images_shared_sea_r{r}"
        if not (d / "probes.csv").exists() or not (d / "waves" / "wave_rays.csv").exists(): continue
        c = table(d / "waves" / "wave_rays.csv"); p = list(csv.DictReader(open(d / "probes.csv")))
        t, north, east, w = (np.array([float(x[k]) for x in p]) for k in ("t", "north", "east", "rendered_up"))
        h = np.array([float(x["hull_up"]) for x in p])
        m = (t > 20) & (t < 300); kept = (2 * math.pi / c["k"] >= 8).astype(float)
        def sea(gain, delay=0.0):
            ph = np.outer(north, c["k"] * np.cos(c["psi"])) + np.outer(east, c["k"] * np.sin(c["psi"])) - np.outer(t - delay, c["omega"]) + c["phase"]
            v = (gain * c["a"] * np.sin(ph)).sum(axis=1)
            return (v - v[m].mean())[m]
        def rms(x): return float(np.sqrt(np.mean(x**2)))
        y = (w - w[m].mean())[m]; exact = sea(np.ones(len(c["a"]))); short = sea(kept)
        fit = min((rms(sea(kept * np.exp(-0.5 * (c["k"] * s)**2), tau) - y), s, tau) for s in np.arange(0, 3.01, 0.1) for tau in np.arange(0, 0.11, 0.01))
        smooth = sea(kept * np.exp(-0.5 * (c["k"] * fit[1])**2))
        rows.append([r, rms(y - exact), rms(exact - short), rms(short - smooth), rms(smooth - sea(kept * np.exp(-0.5 * (c["k"] * fit[1])**2), fit[2])), fit[0], fit[1], fit[2], rms((h - h[m].mean())[m] - exact)])
    if rows:
        save("render_error.csv", ["repeat", "rendered_minus_exact_m", "left_out_m", "smoothing_m", "delay_m", "rest_m", "smoothing_sigma_m", "delay_s", "heave_minus_exact_m"], [[round(v, 3) for v in x] for x in rows])
        a = np.array(rows).mean(axis=0)
        NUM["render"] = {"total_m": f"{a[1]:.3f}", "left_out_m": f"{a[2]:.3f}", "smoothing_m": f"{a[3]:.3f}", "delay_m": f"{a[4]:.3f}", "rest_m": f"{a[5]:.3f}",
                         "sigma_m": f"{a[6]:.1f}", "delay_s": f"{a[7]:.2f}", "heave_exact_m": f"{a[8]:.3f}"}


def images_by_force():
    """Q2 across sea states: heave against rendered water, per seed, shared sea against independent phases and the renderer's native ocean.
    A seed is one independent repeat; the samples of a run are not, the waves being correlated in time."""
    rows, out, by_force = [], {}, {}
    for b in (3, 5, 7):
        runs = {"shared": {}, "separate": {}, "native": {}}
        for seed in (1, 2, 3, 4, 5):
            for name in runs:
                f = DATA / f"images_{name}_force{b}_seed{seed}_r1" / "probes.csv"
                if not f.exists() or sum(1 for _ in open(f)) < 2: continue
                p = table(f); m = p["t"] > 20
                h, w = p["hull_up"][m] - p["hull_up"][m].mean(), p["rendered_up"][m] - p["rendered_up"][m].mean()
                runs[name][seed] = (float(np.corrcoef(h, w)[0, 1]), float(np.sqrt(np.mean((h - w)**2))), float(h.std()), float(w.std()))
                rows.append([b, seed, name] + [round(v, 3) for v in runs[name][seed]])
        by_force[b] = runs
        for name, v in runs.items():
            if not v: continue
            a = np.array(list(v.values()))
            out[f"{name}_{b}_corr"], out[f"{name}_{b}_rms"], out[f"{name}_{b}_water"] = pm(a[:, 0], 2), pm(a[:, 1], 2), pm(a[:, 3], 2)
            out[f"{name}_{b}_corr_mean"], out[f"{name}_{b}_rms_mean"] = f"{a[:, 0].mean():.2f}", f"{a[:, 1].mean():.2f}"
            if name == "shared": out[f"heave_{b}"] = pm(a[:, 2], 2)
        for key, other in (("diff", "separate"), ("diff_native", "native")):
            pairs = sorted(set(runs["shared"]) & set(runs[other]))
            if len(pairs) < 2: continue
            for col, metric in ((0, "corr"), (1, "rms")):
                d = np.array([runs["shared"][s][col] - runs[other][s][col] for s in pairs])
                half = T95[len(d)] * d.std(ddof=1) / math.sqrt(len(d))
                out[f"{key}_{b}_{metric}"] = f"{d.mean():.2f} [{d.mean() - half:.2f}, {d.mean() + half:.2f}]"
    if not rows: return
    save("images_by_force.csv", ["force", "seed", "condition", "correlation", "rms_m", "heave_std_m", "rendered_std_m"], rows); NUM["seas"] = out
    # Every seed is drawn: the individual results, not only their means.
    fig, axs = plt.subplots(1, 2, figsize=(3.4, 1.25))
    for ax, col, ylabel in zip(axs, (0, 1), ("correlation", "RMS difference (m)")):
        for name, label, color, marker, shift in (("shared", "shared", BLUE, "o", -0.2), ("native", "native ocean", ORANGE, "x", 0.0), ("separate", "independent phases", MUTED, "+", 0.2)):
            x = [i + shift for i, b in enumerate(by_force) for _ in by_force[b][name]]
            y = [v[col] for b in by_force for v in by_force[b][name].values()]
            ax.scatter(x, y, s=9, color=color, marker=marker, linewidths=0.8, label=label)
        ax.set_xticks(range(len(by_force))); ax.set_xticklabels(list(by_force)); ax.set_xlabel("Beaufort force"); ax.set_ylabel(ylabel)
        ax.grid(True, color=GRID, lw=0.5); ax.set_axisbelow(True)
        for sp in ("top", "right"): ax.spines[sp].set_visible(False)
    # Inside the RMS panel, whose upper left stays empty: no band above the panels, no overlap with the axis labels.
    axs[1].legend(loc="upper left", frameon=False, fontsize=6, handletextpad=0.2, borderaxespad=0.1, labelspacing=0.2)
    fig.tight_layout(pad=0.2, w_pad=0.8); fig.savefig(FIG / "eval_seas.pdf"); plt.close(fig)


def images_change():
    """The rendered water against the hull through a change of weather: before, during and after the fade."""
    t_c, ramp = 120.0, 30.0
    windows = (("before", 20.0, t_c), ("during", t_c, t_c + ramp), ("after", t_c + ramp, 300.0))
    corr, rows = {w[0]: [] for w in windows}, []
    for r in REPEATS:
        f = DATA / f"images_shared_change_r{r}" / "probes.csv"
        if not f.exists(): continue
        p = table(f)
        for name, a, b in windows:
            m = (p["t"] > a) & (p["t"] < b)
            h, w = p["hull_up"][m] - p["hull_up"][m].mean(), p["rendered_up"][m] - p["rendered_up"][m].mean()
            corr[name].append(float(np.corrcoef(h, w)[0, 1]))
            rows.append([r, name, round(corr[name][-1], 3), round(float(np.sqrt(np.mean((h - w)**2))), 3)])
    if rows:
        save("images_change.csv", ["repeat", "window", "correlation", "rms_m"], rows)
        NUM["change"] = {f"corr_{name}": pm(v, 2) for name, v in corr.items()}


def signed_legs(d, agent):
    """Signed offset of a vehicle from each leg of its path, median over the last three quarters of the leg: (target x, target y, offset)."""
    s = table(d / "csv" / f"{agent}.csv"); out = []
    ok = np.isfinite(s["target_x"])
    for tx, ty in dict.fromkeys(zip(s["target_x"][ok], s["target_y"][ok])):
        m = (s["target_x"] == tx) & (s["target_y"] == ty)
        x, y = s["pos_x"][m], s["pos_y"][m]
        if len(x) < 10: continue
        u = np.array([tx - x[0], ty - y[0]]); u /= np.linalg.norm(u)
        e = -(x - tx) * u[1] + (y - ty) * u[0]
        out.append((float(tx), float(ty), float(np.median(e[len(e) // 4:]))))
    return out


def navigation():
    """Q3. Reference navigation against the EKF, three runs each: distance to the path, error of the estimate."""
    rows, out, legs = [], {}, []
    for mode, dirs in (("reference", [f"nav_reference_r{r}" for r in REPEATS]), ("ekf", [f"nav_ekf_seed{r}_r1" for r in REPEATS])):
        est, path = [], []
        for name in dirs:
            d = DATA / name
            if not (d / "nav_error.csv").exists(): continue
            _, pos, _ = nav_errors(d / "nav_error.csv")
            est.append(math.sqrt(np.mean(pos**2))); path.append(float(path_error(d, "wamv_xdyn0").mean()))
            legs += [[mode, name] + [round(v, 3) for v in leg] for leg in signed_legs(d, "wamv_xdyn0")]
        if path:
            rows.append([mode, len(path), path, est]); out[f"path_{mode}"] = pm(path, 2)
            if mode == "ekf": out["estimate_ekf"] = pm(est, 2)
    if rows:
        save("navigation.csv", ["navigation", "runs", "distance_to_path_m_per_run", "estimate_error_m_per_run"], rows); NUM["nav"] = out
        save("navigation_legs.csv", ["navigation", "run", "target_x", "target_y", "median_signed_offset_m"], legs)


def repeat_tracks(runs, name):
    """Position of a vehicle in each repeat, every 0.5 s on a common time. A PX4 quadrotor flies on the aerial clock and the recorder stamps it
    with the sea clock, so its flight is taken from the log of PX4, from arming; every other vehicle from the recorder."""
    if name.startswith("x500_px4"):
        tracks = [np.genfromtxt(d / "px4_track.csv", delimiter=",", names=True) for d in runs]
        n = min(len(x) for x in tracks)
        return [np.c_[x["x"], x["y"], x["z"]][:n:5] for x in tracks]
    tracks = [table(d / "csv" / f"{name}.csv") for d in runs]
    t = np.arange(max(x["sim_time_s"][0] for x in tracks), min(x["sim_time_s"][-1] for x in tracks), 0.5)
    return [np.c_[[np.interp(t, x["sim_time_s"], x[k]) for k in ("pos_x", "pos_y", "pos_z")]].T for x in tracks]


def spread(base, vehicles):
    """Largest position difference of each vehicle across the repeats of one scenario."""
    runs = [DATA / f"{base}_r{r}" for r in REPEATS if (DATA / f"{base}_r{r}" / "csv").exists()]
    if len(runs) < 2: return {}
    out = {}
    for name, key in vehicles:
        pos = repeat_tracks(runs, name)
        out[f"spread_{key}_m"] = f"{max(np.linalg.norm(p - pos[0], axis=1).max() for p in pos[1:]):.2f}"
        out[f"path_{key}_m"] = f"{path_difference(pos):.2f}"
    return out


def path_difference(pos):
    """Largest distance from a repeat's trajectory to the path of the first repeat, at any time: the path itself,
    without the timing offsets of real time (a quadrotor at 10 m/s that starts 1 s later is 10 m behind).
    The path is the line through the samples of the first repeat: the distance to the samples alone adds up to
    half their spacing, which is 0.5 s of travel, close to 3 m for the quadrotor."""
    a, ab = pos[0][:-1], np.diff(pos[0], axis=0)
    l2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    def to_path(p):
        s = np.clip(((p[:, None, :] - a[None]) * ab[None]).sum(axis=2) / l2, 0, 1)
        return np.linalg.norm(a[None] + s[..., None] * ab[None] - p[:, None, :], axis=2).min(axis=1)
    return max(to_path(p).max() for p in pos[1:])


# A point 1 m beside the middle of a 10 m segment, between its two samples: 1 m from the path, 5.1 m from either sample.
assert abs(path_difference([np.array([[0.0, 0, 0], [10, 0, 0]]), np.array([[5.0, 1, 0]])]) - 1) < 1e-12


def other_scenarios():
    """Q1. The two other generated scenarios: how far the repeats' trajectories drift apart."""
    for group, base, vehicles in (("survey", "underwater_survey_date", (("bluerov_transect0", "rov"), ("lrauv_xdyn0", "auv"))),
                                  ("wakes", "aerial_surface_wakes", (("x500_px4_patrol0", "aerial"), ("wamv_xdyn0", "surface")))):
        out = spread(base, vehicles)
        if out: NUM[group] = out


def performance():
    """Appendix. Lowest real-time factor, mean machine CPU and memory, of representative runs."""
    out = {}
    for key, name in (("multi", "multidomain_weather_change_r1"), ("images", "images_shared_sea_r1"),
                      ("nobag", "images_shared_sea_nobag_r1"), ("ekf", "nav_ekf_seed1_r1")):
        d = DATA / name
        if not (d / "load.csv").exists() or not (d / "rtf.txt").exists(): continue
        l = list(csv.DictReader(open(d / "load.csv")))[10:]  # after start-up
        out[f"{key}_rtf"] = f"{float((d / 'rtf.txt').read_text().split()[3]):.3f}"
        out[f"{key}_cpu"] = f"{np.mean([float(x['cpu_percent']) for x in l]):.0f}"
        out[f"{key}_mem"] = f"{np.mean([float(x['memory_used_gb']) for x in l]):.1f}"
    if out: NUM["perf"] = out
    s = DATA / "images_shared_sea_r1" / "streams.csv"
    if s.exists():
        rate = [r["rate_hz"] for r in csv.DictReader(open(s)) if r["topic"].endswith("/image")]
        if rate: NUM["dataset"] = {"image_rate_hz": rate[0]}


def paired(d):
    """Mean of paired differences with its 95 % confidence interval."""
    half = T95[len(d)] * d.std(ddof=1) / math.sqrt(len(d))
    return f"{d.mean():.2f} [{d.mean() - half:.2f}, {d.mean() + half:.2f}]"


def wamv_guidance():
    """Q3, at the surface: on the long path and five seas at force 6, guidance (line of sight or its integral form) and navigation (ground truth or EKF), paired by seed."""
    corners = np.array([[20.0, 0.0], [20.0, 130.0], [60.0, 130.0], [60.0, 0.0]])  # east, north
    modes = {"los": "wamv_los_seed{}_r1", "ilos": "wamv_ilos_seed{}_r1", "los_ekf": "nav_ekf_long_los_seed{}_r1", "ilos_ekf": "nav_ekf_long_ilos_seed{}_r1"}
    rows, legs_mean, whole, estimate = [], {m: [] for m in modes}, {m: [] for m in modes}, []
    memory = []
    offset, swing = {m: [] for m in modes}, {m: [] for m in modes}  # steady offset: |mean signed offset| over the long legs
    for mode, pattern in modes.items():
        for seed in (1, 2, 3, 4, 5):
            d = DATA / pattern.format(seed); f = d / "csv" / "wamv_xdyn0.csv"
            if not f.exists(): continue
            s = table(f); legs = long_legs(np.c_[s["pos_x"], s["pos_y"]], corners, 30.0)
            ok = (s["sim_time_s"] > 45) & np.isfinite(s["cross_track_error_m"])
            legs_mean[mode].append(float(np.mean([x[2] for x in legs]))); whole[mode].append(float(s["cross_track_error_m"][ok].mean()))
            offset[mode].append(float(np.mean([abs(x[1]) for x in legs]))); swing[mode].append(float(np.mean([x[3] for x in legs])))
            if (d / "nav_error.csv").exists():
                a, err, _ = nav_errors(d / "nav_error.csv"); estimate.append(math.sqrt(np.mean(err**2))); memory.append(error_memory(a))
            rows.append([mode, seed, round(legs_mean[mode][-1], 3), round(whole[mode][-1], 3)] + [round(x[1], 3) for x in legs])
    if rows: save("wamv_guidance.csv", ["mode", "seed", "mean_distance_on_long_legs_m", "mean_distance_on_the_whole_path_m", "signed_offset_first_long_leg_m", "signed_offset_second_long_leg_m"], rows)
    out = {}
    for m in modes:
        if len(legs_mean[m]) == 5:
            out[f"legs_{m}"], out[f"whole_{m}"], out[f"offset_{m}"], out[f"swing_{m}"] = pm(legs_mean[m], 2), pm(whole[m], 2), pm(offset[m], 2), pm(swing[m], 2)
    for key, a, b in (("diff_ilos", "los", "ilos"), ("diff_ekf_los", "los", "los_ekf"), ("diff_ekf_ilos", "ilos", "ilos_ekf")):
        if len(legs_mean[a]) == 5 and len(legs_mean[b]) == 5:
            out[key] = paired(np.array(legs_mean[b]) - np.array(legs_mean[a]))
            out[key + "_whole"] = paired(np.array(whole[b]) - np.array(whole[a]))
            out[key + "_offset"] = paired(np.array(offset[b]) - np.array(offset[a])); out[key + "_swing"] = paired(np.array(swing[b]) - np.array(swing[a]))
    # Guidance by navigation: does the effect of the filter depend on the guidance law?
    if all(len(legs_mean[m]) == 5 for m in modes):
        l, w = ({m: np.array(v[m]) for m in modes} for v in (legs_mean, whole))
        out["interaction"] = paired((l["ilos_ekf"] - l["ilos"]) - (l["los_ekf"] - l["los"]))
        out["interaction_whole"] = paired((w["ilos_ekf"] - w["ilos"]) - (w["los_ekf"] - w["los"]))
    if estimate: out["estimate_ekf"], out["estimate_ekf_mean"] = pm(estimate, 2), f"{np.mean(estimate):.2f}"
    if memory: out["estimate_memory_s"], out["estimate_20s_m"] = f"{np.mean([m[0] for m in memory]):.1f}", f"{np.mean([m[1] for m in memory]):.2f}"
    if out: NUM["wamv_guid"] = out


def error_memory(a):
    """Estimate error of a run (nav_errors table), once the mission runs: (time for its autocorrelation to fall below 1/e, s;
    RMS of its 20 s moving average, m). A short memory is noise that a slow hull does not follow."""
    t = a[:, 0] - a[0, 0]; m = t > 45; e = a[m, 1:3] - a[m, 4:6]; e = e - e.mean(axis=0); dt = float(np.median(np.diff(t[m])))
    lags = np.arange(1, int(30 / dt)); c = np.array([np.mean(np.sum(e[:-l] * e[l:], axis=1)) for l in lags]) / np.mean(np.sum(e * e, axis=1))
    n = int(20 / dt); slow = np.c_[[np.convolve(e[:, i], np.ones(n) / n, "valid") for i in (0, 1)]].T
    return float(lags[np.argmax(c < 1 / math.e)] * dt), float(np.sqrt(np.mean(np.sum(slow**2, axis=1))))


def long_legs(p, corners, skip):
    """On each long leg, past `skip` metres from its turn: (leg, mean signed offset, mean distance, std of the offset about its mean).
    Line of sight holds a steady offset there; the turns are another matter."""
    legs = []
    for a, b in zip(corners, corners[1:]):
        length = np.linalg.norm(b - a); u = (b - a) / length
        along, across = (p - a) @ u, (p - a) @ np.array([-u[1], u[0]])
        legs.append((length, along, across, np.hypot(across, np.where(along < 0, along, np.where(along > length, along - length, 0.0)))))
    nearest = np.argmin(np.array([leg[3] for leg in legs]), axis=0)
    out = []
    for i, (length, along, across, _) in enumerate(legs):
        m = (nearest == i) & (along > skip) & (along < length)
        if length >= 2 * skip and m.sum() > 10: out.append((i, float(across[m].mean()), float(np.abs(across[m]).mean()), float(across[m].std())))
    return out


def to_polyline(p, corners):
    """Distance of each point of p to a polyline."""
    best = np.full(len(p), np.inf)
    for a, b in zip(corners, corners[1:]):
        u = np.clip((p - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        best = np.minimum(best, np.linalg.norm(p - (a + u[:, None] * (b - a)), axis=1))
    return best


def guidance():
    """Q3: distance to the path with two right-angle turns, mean and largest, for each guidance law, under water and in the air."""
    corners = np.array([[0.0, 0.0], [60.0, 0.0], [60.0, 60.0], [0.0, 60.0]])  # north, east, from the start
    def to_path(p): return to_polyline(p, corners)
    rows = []
    for group, base, vehicle in (("guid", "rov_turns", "bluerov_transect0"), ("guid_air", "x500_turns", "x500_kinematic0")):
        out = {}
        for law in ("los", "pure_pursuit", "ilos"):
            mean, largest, legs, offs = [], [], [], []
            for r in REPEATS:
                f = DATA / f"{base}_{law}_r{r}" / "csv" / f"{vehicle}.csv"
                if not f.exists(): continue
                s = table(f); p = np.c_[s["pos_y"] - s["pos_y"][0], s["pos_x"] - s["pos_x"][0]]; d = to_path(p)  # the table is east, north
                lg = long_legs(p, corners, 15.0)
                mean.append(float(d.mean())); largest.append(float(d.max())); legs.append(float(np.mean([x[2] for x in lg]))); offs.append(float(np.mean([abs(x[1]) for x in lg])))
                rows.append([base, law, r, round(mean[-1], 3), round(largest[-1], 3), round(legs[-1], 3), round(offs[-1], 3)])
            if mean: out[f"mean_{law}"] = pm(mean, 2); out[f"max_{law}"] = pm(largest, 2); out[f"legs_{law}"] = pm(legs, 2); out[f"offset_{law}"] = pm(offs, 2)
        if group == "guid":  # under water the current changes with the date: the two laws over the same five dates
            dates = {law: [] for law in ("los", "pure_pursuit", "ilos")}
            for law in dates:
                first = [(m, l, g_, o) for b_, g, _, m, l, g_, o in rows if b_ == base and g == law]
                if first: dates[law].append(tuple(np.mean(first, axis=0)))
                for i in range(2, 6):
                    f = DATA / f"{base}_{law}_date{i}_r1" / "csv" / f"{vehicle}.csv"
                    if not f.exists(): continue
                    s = table(f); p = np.c_[s["pos_y"] - s["pos_y"][0], s["pos_x"] - s["pos_x"][0]]; d = to_path(p); lg = long_legs(p, corners, 15.0)
                    dates[law].append((float(d.mean()), float(d.max()), float(np.mean([x[2] for x in lg])), float(np.mean([abs(x[1]) for x in lg]))))
                    rows.append([f"{base}_date{i}", law, 1] + [round(v, 3) for v in dates[law][-1]])
            for law, tag in (("pure_pursuit", "diff"), ("ilos", "diff_ilos")):
                if len(dates["los"]) == 5 and len(dates[law]) == 5:
                    a, b_ = np.array(dates["los"]), np.array(dates[law])
                    for col, key in ((0, "mean"), (1, "max"), (2, "legs"), (3, "offset")):
                        out[f"{key}_los"], out[f"{key}_{law}"] = pm(a[:, col], 2), pm(b_[:, col], 2)
                        out[f"{tag}_{key}"] = paired(b_[:, col] - a[:, col])
        if out: NUM[group] = out
    if rows: save("guidance.csv", ["path", "guidance", "repeat", "mean_distance_to_path_m", "largest_distance_to_path_m", "mean_distance_on_long_legs_m", "steady_offset_on_long_legs_m"], rows)


def three_domains():
    """One dataset with a camera per domain: rate and latency of each camera, over three runs."""
    rows, out = [], {}
    for domain, vehicle in (("aerial", "x500_kinematic0"), ("surface", "wamv_xdyn0"), ("underwater", "bluerov_transect0")):
        rate, lat, pair = [], [], []
        for r in REPEATS:
            d = DATA / f"images_three_domains_r{r}"
            if not (d / "image_pairs.csv").exists(): continue
            rate += [float(x["rate_hz"]) for x in csv.DictReader(open(d / "streams.csv")) if x["topic"].endswith(f"{vehicle}/inspection/image")]
            lat += [float(x["latency_s"]) for x in csv.DictReader(open(d / "image_pairs.csv")) if x["topic"].endswith(f"{vehicle}/inspection/image")]
            pair += [abs(float(x["pair_s"])) for x in csv.DictReader(open(d / "image_pairs.csv")) if x["topic"].endswith(f"{vehicle}/inspection/image")]
        if rate:
            rows.append([domain, round(float(np.mean(rate)), 2), round(float(np.mean(lat)), 3), round(float(np.max(lat)), 3)])
            out[f"{domain}_rate_hz"], out[f"{domain}_latency_s"], out[f"{domain}_pair_s"] = f"{np.mean(rate):.2f}", f"{np.mean(lat):.2f}", f"{max(pair):.2f}"
    if rows:
        out["rate_hz"], out["latency_mean_s"], out["latency_max_s"] = f"{np.mean([r[1] for r in rows]):.1f}", f"{np.mean([r[2] for r in rows]):.2f}", f"{max(r[3] for r in rows):.2f}"
        out["pair_max_s"] = max(out[f"{d}_pair_s"] for d in ("aerial", "surface", "underwater"))
    if (RES / "cameras.csv").exists():  # three_cameras.py: the images of Fig. cameras
        stamps = [float(x["stamp_s"]) for x in csv.DictReader(open(RES / "cameras.csv"))]
        out["figure_time_s"], out["figure_spread_s"] = f"{np.mean(stamps):.0f}", f"{max(stamps) - min(stamps):.2f}"
    if rows: save("three_domains.csv", ["domain", "rate_hz", "mean_latency_s", "max_latency_s"], rows); NUM["domains"] = out


def path_distance(s, key):
    """Distance to the path of a team vehicle, once its mission runs: the quadrotor arms at 60 s and has climbed by 105 s, and PX4
    cuts the corners, so its patrol is measured here, not by the recorder's leg; the others by the recorder's cross-track error."""
    if key == "aerial": return to_polyline(np.c_[s["pos_x"], s["pos_y"]], RACETRACK)[s["sim_time_s"] > 105]
    ok = (s["sim_time_s"] > 45) & np.isfinite(s["cross_track_error_m"]); return s["cross_track_error_m"][ok]


def team_sweep():
    """Q1: one mission for the three domains, in which only the Beaufort force changes: distance to the path of each vehicle, over three seas."""
    vehicles = (("aerial", "x500_px4_patrol0", "quadrotor"), ("surface", "wamv_xdyn0", "WAM-V"), ("underwater", "bluerov_transect0", "BlueROV2"))
    forces, rows, out, curves = range(2, 8), [], {}, {}
    for key, name, _ in vehicles:
        for b in forces:
            means = []
            for seed in (1, 2, 3):
                f = DATA / f"team_force{b}_seed{seed}_r1" / "csv" / f"{name}.csv"
                if not f.exists(): continue
                e = path_distance(table(f), key)
                means.append(float(e.mean()))
                rows.append([b, seed, key, round(means[-1], 3), round(float(np.median(e)), 3), round(float(e.max()), 3)])
            if means:
                out[f"{key}_{b}"] = pm(means, 2)
                curves.setdefault(key, []).append((b, np.mean(means), np.std(means, ddof=1)))
    if not rows: return
    save("team_sweep.csv", ["force", "seed", "domain", "mean_distance_to_path_m", "median_distance_to_path_m", "largest_distance_to_path_m"], rows)
    # Execution variability on this same metric: standard deviation over the three repeats of one file. The team file itself was
    # not repeated; the files that were carry the same vehicles, missions and metric: the PX4 patrol (two files), the WAM-V's
    # path at force 5, the BlueROV2's path on a date.
    def repeat_sd(base, name, key):
        return float(np.std([path_distance(table(DATA / f"{base}_r{r}" / "csv" / f"{name}.csv"), key).mean() for r in REPEATS], ddof=1))
    sd = {"aerial": max(repeat_sd(b, "x500_px4_patrol0", "aerial") for b in ("multidomain_weather_change", "aerial_surface_wakes")),
          "surface": repeat_sd("aerial_surface_wakes", "wamv_xdyn0", "surface"), "underwater": repeat_sd("rov_turns_los", "bluerov_transect0", "underwater")}
    growth = {k: curves[k][-1][1] - curves[k][0][1] for k in sd}  # force 7 minus force 2
    for k in sd: out[f"repeat_sd_{k}"], out[f"growth_{k}"] = f"{sd[k]:.3f}", f"{growth[k]:.2f}"
    out["repeat_sd_max"], out["growth_min"], out["growth_max"] = f"{max(sd.values()):.3f}", f"{min(growth.values()):.2f}", f"{max(growth.values()):.2f}"
    # Over sea seeds the WAM-V spreads far more than over repeats: the drawn sea, not real time, sets the variability.
    out["seed_sd_surface_7"] = f"{curves['surface'][-1][2]:.2f}"
    out["seed_over_repeat_surface_7"] = f"{curves['surface'][-1][2] / sd['surface']:.0f}"
    # The BlueROV2 at force 6, on its two long legs, against line of sight: offset = lookahead x cross current / speed,
    # the current being the drift of the drifter at the same depth in the same weather, a run without any control.
    d = DATA / "multidomain_weather_change_r1" / "csv" / "mine_drift0.csv"
    if d.exists() and (DATA / "team_force6_seed1_r1").exists():
        # Force 6 holds from 170 s: the change starts at 140 s and ramps for 30 s.
        m = table(d); w = m["sim_time_s"] > 180; dt = m["sim_time_s"][w][-1] - m["sim_time_s"][w][0]
        vx, vy = [abs(m[k][w][-1] - m[k][w][0]) / dt for k in ("pos_x", "pos_y")]
        lookahead, speed = 5.0, 0.5
        on_y, on_x = [], []  # the leg along y is crossed by vx, the leg along x by vy
        for seed in (1, 2, 3):
            s = table(DATA / f"team_force6_seed{seed}_r1" / "csv" / "bluerov_transect0.csv"); t, e = s["sim_time_s"], s["cross_track_error_m"]
            for tx, store in ((-30.0, on_y), (30.0, on_x)):  # the path turns at x = -30, then at x = 30
                leg = (np.abs(s["target_x"] - tx) < 0.5) & (np.abs(s["target_y"] - 60.0) < 0.5) & np.isfinite(e)
                store.append(float(e[leg & (t > t[leg][0] + 30)].mean()))
        out["los_predicted_y"], out["los_measured_y"] = f"{lookahead * vx / speed:.2f}", f"{np.mean(on_y):.2f}"
        out["los_predicted_x"], out["los_measured_x"] = f"{lookahead * vy / speed:.2f}", f"{np.mean(on_x):.2f}"
    NUM["team"] = out
    # One panel per domain, each on its own scale: the domains are not compared with each other. Every seed is drawn, offset
    # sideways so that seeds that agree stay visible as three points: the mean alone would hide spreads below the marker size.
    fig, axs = plt.subplots(1, 3, figsize=(3.4, 1.25))
    for ax, (key, _, label) in zip(axs, vehicles):
        c = np.array(curves[key])
        ax.plot(c[:, 0], c[:, 1], color=BLUE, lw=1.2, zorder=1, label="mean")
        seeds = np.array([(r[0] + 0.18 * (r[1] - 2), r[3]) for r in rows if r[2] == key])
        ax.scatter(seeds[:, 0], seeds[:, 1], s=7, facecolors="white", edgecolors=BLUE, linewidths=0.7, zorder=2, label="sea seed")
        ax.set_title(label, fontsize=7, pad=2); ax.set_xticks(list(forces)); ax.set_ylim(bottom=0)
        ax.grid(True, color=GRID, lw=0.5); ax.set_axisbelow(True)
        for sp in ("top", "right"): ax.spines[sp].set_visible(False)
    axs[0].set_ylabel("distance to path (m)"); axs[1].set_xlabel("Beaufort force")
    # Inside the BlueROV2 panel, whose upper left stays empty: the figure keeps its height.
    axs[2].legend(loc="upper left", frameon=False, fontsize=6, handlelength=1.2, handletextpad=0.3, borderaxespad=0.1, labelspacing=0.2)
    fig.tight_layout(pad=0.2, w_pad=0.6); fig.savefig(FIG / "eval_team.pdf"); plt.close(fig)


def current_drift():
    """Q2, under water: the drift of each drifter against the recorded current at its depth."""
    rows = []
    for r in REPEATS:
        d = DATA / f"current_drift_date_r{r}"
        if not (d / "waves" / "current_profile.csv").exists(): continue
        p = list(csv.DictReader(open(d / "waves" / "current_profile.csv")))
        depth, vn, ve = (np.array([float(x[k]) for x in p]) for k in ("depth_m", "vx_north_ms", "vy_east_ms"))
        for f in sorted((d / "csv").glob("mine_*m0.csv")):
            s = table(f); t = s["sim_time_s"]; m = t > 60
            east, north = (float(np.polyfit(t[m], s[k][m], 1)[0]) for k in ("pos_x", "pos_y"))
            z = float(-s["pos_z"][m].mean())
            rows.append([r, round(z, 1), north, east, float(np.interp(z, depth, vn)), float(np.interp(z, depth, ve))])
    if not rows: return
    save("current_drift.csv", ["repeat", "depth_m", "drift_north_ms", "drift_east_ms", "current_north_ms", "current_east_ms"], [[x[0], x[1]] + [round(v, 4) for v in x[2:]] for x in rows])
    a = np.array(rows)
    per_run = [float(np.sqrt(np.mean(np.sum((a[a[:, 0] == r, 2:4] - a[a[:, 0] == r, 4:6])**2, axis=1)))) for r in sorted(set(a[:, 0]))]
    NUM["drift"] = {"rms_mm_s": f"{1000 * np.mean(per_run):.1f}", "current_max_ms": f"{np.hypot(a[:, 4], a[:, 5]).max():.2f}", "depths": len(set(a[:, 1]))}


def current_profile():
    """Drift speed of mines at six depths before and after the change of weather: the simulated current profile."""
    d = DATA / "current_profile_change_r1" / "csv"
    if not d.exists(): return
    rows = []
    depth_of = lambda f: int(f.name.split("_")[1].split("m")[0])  # mine_<depth>m0.csv
    for f in sorted(d.glob("mine_*m0.csv"), key=depth_of):
        s = table(f); t = s["sim_time_s"]; depth = depth_of(f)
        v = [float(np.hypot(*(np.polyfit(t[m], s[k][m], 1)[0] for k in ("pos_x", "pos_y")))) for m in ((t > 30) & (t < 80), t > 120)]
        rows.append([depth, round(v[0], 4), round(v[1], 4)])
    save("current_profile.csv", ["depth_m", "speed_force3_ms", "speed_force6_ms"], rows)
    fig, ax = plt.subplots(figsize=(2.2, 2.0))
    r = np.array(rows)
    ax.plot(r[:, 1], r[:, 0], "o-", color=MUTED, ms=3, label="force 3")
    ax.plot(r[:, 2], r[:, 0], "o-", color=BLUE, ms=3, label="force 6")
    ax.invert_yaxis(); ax.set_xlabel("current speed (m/s)"); ax.set_ylabel("depth (m)")
    ax.grid(True, color=GRID, lw=0.5); ax.legend(frameon=False, fontsize=7)
    for sp in ("top", "right"): ax.spines[sp].set_visible(False)
    fig.tight_layout(pad=0.2); fig.savefig(FIG / "current_profile.pdf"); plt.close(fig)


def scenarios():
    """Q1: what the scenario files of the runs cover, and how far two compared files differ."""
    def leaves(x, prefix=""):
        if isinstance(x, dict):
            for k, v in x.items():
                if k != "_comment": yield from leaves(v, f"{prefix}/{k}")
        elif isinstance(x, list):
            for i, v in enumerate(x): yield from leaves(v, f"{prefix}/{i}")
        else: yield prefix, x
    def entries(a, b):
        p, q = [dict(leaves(json.loads((HERE / "scenarios" / f"{n}.json").read_text()))) for n in (a, b)]
        return [k for k in set(p) | set(q) if p.get(k, None) != q.get(k, None)]
    names = [f.stem for f in sorted((HERE / "scenarios").glob("*.json")) if any((DATA / f"{f.stem}_r{r}").exists() for r in REPEATS)]
    types = {"X500": "quadrotor", "Wamv": "WAM-V", "Bluerov": "BlueROV2", "Lrauv": "LRAUV", "Mine": "drifter"}
    seen = {t for n in names for a in json.loads((HERE / "scenarios" / f"{n}.json").read_text())["agents"] for c, t in types.items() if a["class"].startswith(c)}
    # The comparisons of the paper differ by one entry; the replacement of navigation changes a whole mission block.
    for a, b in (("team_force2_seed1", "team_force7_seed1"), ("team_force2_seed1", "team_force2_seed2"), ("rov_turns_los", "rov_turns_ilos"), ("rov_turns_los", "rov_turns_pure_pursuit"),
                 ("rov_turns_los", "rov_turns_los_date2"), ("wamv_los_seed1", "wamv_ilos_seed1"), ("images_shared_force3_seed1", "images_separate_force3_seed1")):
        d = entries(a, b); assert len(d) == 1, (a, b, d)
    NUM["scen"] = {"files": len(names), "vehicles": ("one", "two", "three", "four", "five", "six", "seven", "eight", "nine")[len(seen) - 1]}  # spelled out in the text


def clocks():
    """The two worlds' clocks: offset of the aerial world from the sea, over the runs with an aerial vehicle that logged both."""
    offsets = []
    for f in sorted(DATA.glob("*_r[123]/clocks.csv")):
        if not list(f.parent.glob("csv/x500*.csv")): continue
        r = list(csv.DictReader(open(f)))
        a, e = [np.array([(float(x["wall_s"]), float(x["sim_s"])) for x in r if x["world"] == w]) for w in ("aerialWorld", "energy")]
        if len(a) < 20 or len(e) < 20: continue
        g = np.arange(max(a[0, 0], e[0, 0]) + 2, min(a[-1, 0], e[-1, 0]) - 2, 1.0)
        offsets.append(np.interp(g, a[:, 0], a[:, 1]) - np.interp(g, e[:, 0], e[:, 1]))
    if offsets:
        NUM["clocks"] = {"runs": len(offsets), "offset_max_s": f"{max(np.abs(o).max() for o in offsets):.2f}", "drift_max_s": f"{max(o.max() - o.min() for o in offsets):.2f}"}


def real_time():
    """Lowest real-time factor over 10 s windows, across all launcher runs (rtf.txt, written by rtf_from_bag.py)."""
    vals = [float(f.read_text().split()[3]) for f in DATA.glob("*/rtf.txt")]
    if vals: NUM["rtf"] = {"min": f"{min(vals):.3f}", "runs": len(vals)}


for step in (sea_states, wave_sensitivity, multi_domain, other_scenarios, images, render_error, images_by_force, images_change, three_domains, team_sweep, current_drift, navigation, guidance, wamv_guidance, current_profile, scenarios, clocks, real_time, performance):
    step()
json.dump(NUM, open(RES / "numbers.json", "w"), indent=1)
# One line per number, under the title of its result, so that the file reads and edits by hand.
TITLES = {"multi": "First scenario: change of weather, three domains", "repeat": "Repeats with identical wave components",
          "survey": "Second scenario: underwater survey", "wakes": "Third scenario: wakes", "sea_states": "Drifting WAM-V across Beaufort forces",
          "images_shared_sea": "Shared environment", "images_separate_seas": "Separate seas", "seas": "Shared and separate seas, by force", "change": "Through a change of weather",
          "render": "Rendered water against the exact sum", "pairing": "Images against poses", "nav": "Navigation replaced", "team": "Distance to the path by force, three domains", "drift": "Underwater drift against the recorded current", "guid": "Guidance replaced, under water", "guid_air": "Guidance replaced, in the air", "domains": "One camera per domain", "rtf": "Real-time factor",
          "perf": "Cost of the runs", "dataset": "Recorded streams", "sens": "Discretisation of the sea"}
with open(RES / "numbers.tex", "w") as f:
    f.write("% One number per line: \\setresult{name}{value}. A value changed here changes wherever \\result{name} appears.\n"
            "% analyze.py rewrites this file from data/.\n")
    width = max(len(f"{g}_{k}") for g, v in NUM.items() for k in v)
    for group in [g for g in TITLES if g in NUM] + [g for g in NUM if g not in TITLES]:
        f.write(f"\n% {TITLES.get(group, group)}\n")
        for key, value in NUM[group].items():
            value = str(value).replace("-", "$-$")
            f.write(f"\\setresult{{{group}_{key}}}{' ' * (width - len(group) - len(key) - 1)} {{{value}}}\n")
print(json.dumps(NUM, indent=1))
if os.environ.get("EXPORT_DIR"):
    import shutil
    out = Path(os.environ["EXPORT_DIR"])
    shutil.copy(RES / "numbers.tex", out / "results" / "numbers.tex")
    for fig in ("eval_render.pdf", "current_profile.pdf", "eval_team.pdf", "eval_seas.pdf"):
        if (RES / fig).exists(): shutil.copy(RES / fig, out / "figures" / "img" / fig)
