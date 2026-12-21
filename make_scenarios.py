#!/usr/bin/env python3
"""Write every mission file of the evaluation into scenarios/. Each file is one run."""
import json, os
from pathlib import Path

HERE = Path(__file__).parent
EX = Path(os.environ.get("GENERIC", Path.home() / "LOTUSim-generic-scenario")) / "src/simulation_run/config"
OUT = HERE / "scenarios"
NAV = {"id": "navigation", "type": "action", "task": "navigation", "params": {}}
WAMV = {"id": "wamv_xdyn", "class": "Wamv", "nb_agents": 1, "xdyn": True,
        "spawn": {"x": 20.0, "y": 0.0, "z": -0.078, "yaw": 0.0}, "tick_rate_hz": 1.0}
MINE = {"id": "mine_drift", "class": "Mine", "nb_agents": 1, "xdyn": True,
        "spawn": {"x": 0.0, "y": -40.0, "z": -10.0, "yaw": 0.0}, "tick_rate_hz": 1.0, "missions": [NAV]}
OCEAN = {"seed": 2, "current": {"speed_ms": 0.0, "direction_deg": 0.0}, "seabed_m": 400}
# Every run records the poses with their simulation time, for its real-time factor (rtf_from_bag.py).
BASE = {"world_file": "energy.world", "renderer_unity": False, "record_csv": True, "record_bag": ["/energy/renderer_poses"]}
DATE = {"date": "2024-08-10T12:00", "place": {"lat": 50.25, "lon": -4.25}, "seed": 2}
OTHER_DATES = ["2024-11-22T12:00", "2024-12-08T12:00", "2025-02-11T12:00", "2025-05-20T12:00"]
PATH = [{"id": "path", "type": "action", "task": "guidance_los_polyline",
         "params": {"waypoints": [[60.0, 0.0, 0.0], [60.0, 30.0, 0.0], [0.0, 30.0, 0.0]],
                    "z_start_m": 0.0, "u_setpoint_ms": 1.0, "lookahead_m": 10.0}},
        {"id": "control", "type": "action", "task": "wamv_control",
         "params": {"kp_psi": 1200.0, "ki_psi": 40.0, "kd_psi": 0.0, "n_max_nm": 300.0, "kp_u": 300.0,
                    "ki_u": 60.0, "kd_u": 0.0, "f_max_n": 500.0, "hold_radius_m": 3.0}},
        {"id": "allocation", "type": "action", "task": "wamv_allocation", "params": {"t_max_n": 250.0}}]


def sensors(seed):
    return {"id": "sensors", "type": "action", "task": "gnss_imu",
            "params": {"gnss_rate_hz": 5.0, "gnss_sigma_m": 1.0, "imu_rate_hz": 50.0, "heading_sigma_deg": 1.0,
                       "tilt_sigma_deg": 0.5, "gyro_sigma_rad_s": 0.005, "seed": seed}}


def write(name, why, **body):
    (OUT / f"{name}.json").write_text(json.dumps({"_comment": [why], **BASE, **body}, indent=1) + "\n")


# A drifting WAM-V in the sea of each Beaufort force, solver alone (run_sea_states.py).
for b in range(1, 13):
    write(f"sea_state_force{b:02d}", f"Drifting WAM-V, Beaufort {b}: does its heave follow the water?",
          weather={"beaufort": b, **OCEAN}, agents=[{**WAMV, "missions": [NAV]}])

# The discretisation of the sea: components per frequency and direction, at forces 5 and 8 (solver alone).
for b in (5, 8):
    for nf, nd in ((16, 4), (32, 8), (64, 16)):
        write(f"wave_sensitivity_force{b:02d}_{nf}x{nd}", f"Beaufort {b} drawn with {nf} frequencies and {nd} directions.",
              weather={"beaufort": b, **OCEAN}, waves={"nfreq": nf, "ndir": nd}, agents=[{**WAMV, "missions": [NAV]}])

# Q1: one file, three domains, a change of weather. Run three times with the same seed.
example = json.loads((EX / "wind_wake_examples/px4_offboard_patrol_test.json").read_text())
QUAD = next(a for a in example["agents"] if a["class"] == "X500")
# A racetrack: out along the turbines, back on a parallel line. Reversing on one line at 11 m/s throws the quadrotor sideways by up to
# 22 m, by an amount that depends on its state at the turn, and PX4 then flies point to point. The recorder stops once every mission
# has ended: three laps keep it flying to the end of the run.
line = QUAD["missions"][0]["params"]["waypoints"]
QUAD["missions"][0]["params"]["waypoints"] = (line + [{**w, "name": w["name"] + "_back", "y": w["y"] + 60.0} for w in reversed(line)]) * 3
# Its feet rest on the ground at this height: at z = 0 they start 0.227 m inside it, and the contact can hold the quadrotor down at full thrust.
QUAD["spawn"] = {**QUAD["spawn"], "z": 0.23}; QUAD["missions"][0]["params"]["spawn"] = {**QUAD["missions"][0]["params"]["spawn"], "z": 0.23}
# PX4 becomes ready on the wall clock: every repeat arms at this simulation time. Its height estimate settles slowly once it fuses
# GNSS, at about 8 s: armed at 20 s, 3 runs in 27 still drifted at 0.1 to 0.3 m/s, and their climb was up to 0.8 s ahead.
QUAD["missions"][0]["params"]["start_time_s"] = 60.0
# The missions of the other vehicles start at a simulation time too, checked at each tick; those of the runs without this entry start at
# the first tick after the spawn, on the wall clock, at 1 Hz.
START = {"mission_start_s": 3.0, "tick_rate_hz": 20.0}
# Waypoints are switched at the rate of the setpoints: faster than the default 10 Hz, repeats drift less apart in time.
QUAD["missions"][0]["params"]["setpoint_rate_hz"] = 50.0
write("multidomain_weather_change", "Force 3 then 6 at t = 140 s over 30 s, for the three domains.",
      weather={"beaufort": 3, "ramp_s": 30, "schedule": [{"t_s": 140, "beaufort": 6}], **OCEAN},
      agents=[QUAD, {**WAMV, **START, "missions": [NAV]}, MINE])

# The same change of weather on other seas, for the variability between seeds.
for seed in (1, 3, 4):
    write(f"multidomain_seed{seed}", f"multidomain_weather_change on the sea of seed {seed}.",
          weather={"beaufort": 3, "ramp_s": 30, "schedule": [{"t_s": 140, "beaufort": 6}], **OCEAN, "seed": seed},
          agents=[QUAD, {**WAMV, **START, "missions": [NAV]}, MINE])

# Q1: two more scenarios, each changing the fleet, the missions and the weather.
ROV = json.loads((EX / "current_examples/transect_ekman.json").read_text())["agents"][0]
AUV = json.loads((EX / "multi_vehicle_examples/lrauv_xdyn.json").read_text())["agents"][0]
write("underwater_survey_date", "A BlueROV2 crosses the current layers and an LRAUV holds station, in the weather of a date.",
      weather=DATE, agents=[ROV, {**AUV, "spawn": {**AUV["spawn"], "x": 30.0}}])
WAKES = [a for a in example["agents"] if a["class"] in ("Wind", "Wake")]
write("aerial_surface_wakes", "A PX4 quadrotor patrols turbine wakes while a WAM-V follows its path, wind and waves from the east at force 5.",
      weather={"beaufort": 5, "direction_deg": 90, **OCEAN}, agents=WAKES + [QUAD, {**WAMV, **START, "missions": [NAV] + PATH}])

# The current profile through the same change of weather: drifting mines at six depths.
DEPTHS = (2, 5, 10, 20, 40, 80)
write("current_profile_change", "Force 3 then 6 at t = 80 s over 30 s: drift of mines at six depths, the current profile.",
      weather={"beaufort": 3, "ramp_s": 30, "schedule": [{"t_s": 80, "beaufort": 6}], **OCEAN},
      agents=[{**MINE, "id": f"mine_{d}m", "spawn": {**MINE["spawn"], "x": 15.0 * i, "z": -float(d)}} for i, d in enumerate(DEPTHS)])

# Q2: a recorded WAM-V mission, with one sea shared by solver and renderer, or a sea of its own for each.
TOPICS = ["/energy/wamv_xdyn0/inspection/image", "/energy/renderer_poses", "/energy/wamv_xdyn0/navigation",
          "/energy/wamv_xdyn0/ais_sensor/ais", "/energy/wave_spectrum", "/aerialWorld/wind"]
# The native ocean is the same file played with -nativeOcean (run.sh): the renderer's own sea, from the same height and direction.
for name, extra in (("images_shared_sea", {}), ("images_separate_seas", {"shared": False}), ("images_native_sea", {})):
    write(name, f"{name}: WAM-V path in the weather of a date, with the renderer and a bag.",
          renderer_unity=True, record_bag=TOPICS, weather={**DATE, **extra},
          agents=[{**WAMV, "class": "WamvInspection", "missions": [NAV] + PATH}])

# Q3, underwater: the BlueROV2's guidance replaced, line of sight against pure pursuit, on a path with two right-angle
# turns: the two laws differ when the vehicle is far from the line, as after a turn, not on a straight line.
TURNS = [[60.0, 0.0, 10.0], [60.0, 60.0, 10.0], [0.0, 60.0, 10.0]]
for law in ("los", "pure_pursuit"):
    rov = json.loads(json.dumps(ROV))
    for m in rov["missions"]:
        if m["task"] == "bluerov_guidance_los":
            m["task"] = f"bluerov_guidance_{law}_polyline"
            m["params"] = {"waypoints": TURNS, "z_start_m": 10.0, "u_setpoint_ms": 0.5, "lookahead_m": 5.0}
    rov["missions"] = [m for m in rov["missions"] if m["task"] != "bluerov_metrics_recorder"]
    rov["spawn"] = {**rov["spawn"], "z": -10.0}
    write(f"rov_turns_{law}", f"BlueROV2 on a path with two turns, guidance {law}, weather of a date.", weather=DATE, agents=[rov])
    # The current changes with the date: the two laws are compared on the same five dates (the first is rov_turns_{law}, run three times).
    for i, date in enumerate(OTHER_DATES, 2):
        write(f"rov_turns_{law}_date{i}", f"BlueROV2 on a path with two turns, guidance {law}, weather of {date}.", weather={**DATE, "date": date}, agents=[rov])

# Q3: integral line of sight in place of line of sight. Line of sight holds an offset lookahead x cross current / speed; this law removes it.
def with_law(missions, law):
    out = json.loads(json.dumps(missions))
    for m in out:
        if m["id"] == "path": m["task"] = law
    return out
rov = json.loads(json.dumps(ROV))
for m in rov["missions"]:
    if m["task"] == "bluerov_guidance_los":
        m["task"] = "bluerov_guidance_ilos_polyline"
        m["params"] = {"waypoints": TURNS, "z_start_m": 10.0, "u_setpoint_ms": 0.5, "lookahead_m": 5.0}
rov["missions"] = [m for m in rov["missions"] if m["task"] != "bluerov_metrics_recorder"]
rov["spawn"] = {**rov["spawn"], "z": -10.0}
write("rov_turns_ilos", "BlueROV2 on a path with two turns, guidance integral line of sight, weather of a date.", weather=DATE, agents=[rov])
for i, date in enumerate(OTHER_DATES, 2):
    write(f"rov_turns_ilos_date{i}", f"BlueROV2 on a path with two turns, guidance integral line of sight, weather of {date}.", weather={**DATE, "date": date}, agents=[rov])

# Q3, in the air: the same guidance modules on a kinematic quadrotor, on the same path, 30 m up.
AIR = [[60.0, 0.0, -30.0], [60.0, 60.0, -30.0], [0.0, 60.0, -30.0]]
def quad(law, cls="X500", x=0.0, y=0.0):
    return {"id": "x500_kinematic", "class": cls, "nb_agents": 1, "sdf_file": "model-battery.sdf", "xdyn": False,
            "spawn": {"x": x, "y": y, "z": 30.0, "yaw": 0.0}, "tick_rate_hz": 2.0,
            "missions": [NAV, {"id": "path", "type": "action", "task": f"guidance_{law}_polyline",
                               "params": {"waypoints": AIR, "z_start_m": -30.0, "u_setpoint_ms": 2.0, "lookahead_m": 5.0}},
                         {"id": "control", "type": "action", "task": "control", "params": {}},
                         {"id": "allocation", "type": "action", "task": "kinematic_allocation", "params": {"w_gain": 0.05}}]}
for law in ("los", "pure_pursuit"):
    write(f"x500_turns_{law}", f"Quadrotor on a path with two turns, guidance {law}.", weather=DATE, agents=[quad(law)])

# Q1: one mission for the three domains, in which the weather alone changes: forces 2 to 7, on three seas each.
team_rov = json.loads(json.dumps(ROV)); team_rov["spawn"] = {**team_rov["spawn"], "x": -30.0, "z": -10.0}
for m in team_rov["missions"]:
    if m["task"] == "bluerov_guidance_los":
        m["task"] = "bluerov_guidance_los_polyline"
        m["params"] = {"waypoints": TURNS, "z_start_m": 10.0, "u_setpoint_ms": 0.5, "lookahead_m": 5.0}
team_rov["missions"] = [m for m in team_rov["missions"] if m["task"] != "bluerov_metrics_recorder"]
# The WAM-V path is long enough for the whole run, so that its turns do not decide its mean distance to the path.
TEAM_PATH = json.loads(json.dumps(PATH)); TEAM_PATH[0]["params"]["waypoints"] = [[130.0, 0.0, 0.0], [130.0, 40.0, 0.0], [0.0, 40.0, 0.0]]
for b in range(2, 8):
    for seed in (1, 2, 3):
        write(f"team_force{b}_seed{seed}", f"Quadrotor, WAM-V and BlueROV2 on their paths at Beaufort {b}, sea of seed {seed}.",
              weather={"beaufort": b, **OCEAN, "seed": seed}, agents=[QUAD, {**WAMV, **START, "missions": [NAV] + TEAM_PATH}, {**team_rov, **START}])

# Q3, at the surface: on the long path and five seas, guidance (line of sight or its integral form) and navigation (ground truth or EKF).
for law, task in (("los", "guidance_los_polyline"), ("ilos", "guidance_ilos_polyline")):
    for seed in (1, 2, 3, 4, 5):
        write(f"wamv_{law}_seed{seed}", f"WAM-V on a long path at force 6, guidance {law}, sea of seed {seed}.",
              weather={"beaufort": 6, **OCEAN, "seed": seed}, agents=[{**WAMV, **START, "missions": [NAV] + with_law(TEAM_PATH, task)}])
        write(f"nav_ekf_long_{law}_seed{seed}", f"The same run with the navigation replaced by robot_localization's EKF (ekf_wamv.yaml).",
              weather={"beaufort": 6, **OCEAN, "seed": seed}, agents=[{**WAMV, **START, "missions": [sensors(seed)] + with_law(TEAM_PATH, task)}])

# Q2, under water: drifters at six depths in the weather of a date, against the recorded current profile.
write("current_drift_date", "Drifters at six depths in the weather of a date: their drift against the current profile of that date.",
      weather=DATE, agents=[{**MINE, "id": f"mine_{d}m", "spawn": {**MINE["spawn"], "x": 15.0 * i, "z": -float(d)}} for i, d in enumerate(DEPTHS)])

# Q2 across sea states, on five seas: for one seed, the files differ only by what the renderer draws, the shared components, the same
# components with phases of its own, or its native ocean (the shared file, played with -nativeOcean).
for b in (3, 5, 7):
    for seed in (1, 2, 3, 4, 5):
        for name, extra, sea in (("shared", {}, "shared sea"), ("separate", {"shared": False}, "independent phases"), ("native", {}, "native ocean of the renderer")):
            write(f"images_{name}_force{b}_seed{seed}", f"WAM-V path at Beaufort {b}, sea of seed {seed}, {sea}, with the renderer and a bag.",
                  renderer_unity=True, record_bag=TOPICS, weather={"beaufort": b, **OCEAN, "seed": seed, **extra},
                  agents=[{**WAMV, "class": "WamvInspection", "missions": [NAV] + PATH}])

# The rendered sea against the hull through a change of weather, the two seas fading.
write("images_shared_change", "WAM-V path with the renderer, force 3 then 6 at t = 120 s over 30 s.",
      renderer_unity=True, record_bag=TOPICS, weather={"beaufort": 3, "ramp_s": 30, "schedule": [{"t_s": 120, "beaufort": 6}], **OCEAN},
      agents=[{**WAMV, "class": "WamvInspection", "missions": [NAV] + PATH}])

# One dataset, one camera per domain, in the same run: the three vehicles head for the same turbine, at (328, -226).
rov = json.loads(json.dumps(ROV)); rov["class"] = "Bluerov2_heavy_current_inspection"; rov["spawn"] = {**rov["spawn"], "x": 324.0, "y": -251.0, "z": -10.0}
for m in rov["missions"]:
    if m["task"] == "bluerov_guidance_los":
        m["task"] = "bluerov_guidance_los_polyline"
        m["params"] = {"waypoints": TURNS, "z_start_m": 10.0, "u_setpoint_ms": 0.5, "lookahead_m": 5.0}
rov["missions"] = [m for m in rov["missions"] if m["task"] != "bluerov_metrics_recorder"]
write("images_three_domains", "A camera on a quadrotor, a WAM-V and a BlueROV2, in the weather of a date.",
      renderer_unity=True, weather=DATE, agents=[quad("los", "X500_inspection", 320.0, -336.0), {**WAMV, "class": "WamvInspection", "spawn": {**WAMV["spawn"], "x": 316.0, "y": -276.0}, "missions": [NAV] + PATH}, rov],
      record_bag=TOPICS + [f"/{w}/{a}/inspection/image" for w in ("energy", "aerialWorld") for a in ("x500_kinematic0", "bluerov_transect0")])

# Cost of recording: the shared-sea run without its bag.
write("images_shared_sea_nobag", "images_shared_sea recording only the poses, for the cost of recording a dataset.",
      renderer_unity=True, record_bag=["/energy/renderer_poses"], weather=DATE, agents=[{**WAMV, "class": "WamvInspection", "missions": [NAV] + PATH}])

# Q3: the navigation module replaced, nothing else changed, at force 4.
write("nav_reference", "Reference navigation (republishes ground truth).",
      weather={"beaufort": 4, **OCEAN}, agents=[{**WAMV, "missions": [NAV] + PATH}])
for seed in (1, 2, 3):
    write(f"nav_ekf_seed{seed}", "Navigation replaced by robot_localization's EKF (ekf_wamv.yaml).",
          weather={"beaufort": 4, **OCEAN}, agents=[{**WAMV, "missions": [sensors(seed)] + PATH}])
