# LOTUSim-Gen — evaluation

The scenario files, scripts, recorded runs and results behind every number measured on LOTUSim-Gen: scenario
generation, dataset recording and module replacement. Each number comes from a scenario file here through one
command; nothing is typed by hand.

## Without a simulator

`data/` holds the tables of every run, so the results rebuild in seconds:

```bash
pip install -r requirements.txt
python3 analyze.py               # results/ from data/; LaTeX typesets the figures
```

The ROS 2 bags and the images are not kept, for their size; `*/streams.csv`, `*/image_pairs.csv` and
`*/bag_metadata.yaml` hold what the analysis reads from them. `weather_cache/` holds the weather of the recorded date,
so no Copernicus Marine account is needed. `results/cameras.csv` and `results/cameras_*.jpg` come from the bag of
`images_three_domains`, which is not kept, through `three_cameras.py`; `analyze.py` reads them as they are.

## Versions

| Repository | Version |
|---|---|
| [LOTUSim](https://github.com/IRL-Crossing-CNRS/LOTUSim) (core) | `v1.3.1`; its `flake.lock` pins [lxdyn](https://github.com/IRL-Crossing-CNRS/lxdyn), the xdyn of the core |
| [LOTUSim-generic-scenario](https://github.com/IRL-Crossing-CNRS/LOTUSim-generic-scenario) | `main` |
| [LOTUSim-Energy](https://github.com/IRL-Crossing-CNRS/LOTUSim-Energy) | `main`, built by `build_player.sh` for the runs with images |

The sea states were repeated with LOTUSim v1.3.1, its lxdyn and LOTUSim-generic-scenario v1.3.1:
`sea_state_force06` gives an identical `csv/wamv0.csv`. In `data/*/wamv.yaml`, `<LOTUSim>` stands for the
core clone; `run_sea_states.py` writes full paths.

Some runs were made with earlier versions of these repositories, and not repeated because the changes since do not
change what they do: `underwater_survey_date`, `nav_*`, `rov_turns_*_r*`, `images_shared_sea*`,
`images_shared_change`, `current_*`, and `x500_turns_*`, `images_three_domains` (the last two with `w_gain` -0.05 in
place of the sign since fixed in `kinematic_allocation`, the same yaw rate).

Build the core, then `colcon build --symlink-install` in the scenario workspace, in the environment `env.sh` opens.
Set the paths at the top of `env.sh` if your clones are elsewhere.

## Rerun the simulations

```bash
source env.sh; GENERIC=$GENERIC python3 make_scenarios.py   # scenarios/*.json, identical to the committed ones
./build_player.sh                # Unity player of the runs with images, once
./run.sh nav_reference 260 1     # one run, into data/nav_reference_r1/
./run_all.sh                     # every launcher run, about 2 h, on an idle machine: the launcher stops other simulations
source env.sh; nix_shell python3 $PWD/run_sea_states.py 0.05 300                          # sea states, solver alone
nix_shell python3 $PWD/run_sea_states.py 0.1 300                                          # same at the live step
nix_shell python3 $PWD/run_sea_states.py 0.05 300 'wave_sensitivity_*.json'              # discretisation
python3 analyze.py               # results/
```

## From each result to its files

| Result | Scenario files (`scenarios/`) | Data (`data/`) | Output (`results/`) |
|---|---|---|---|
| Three generated scenarios, response to a change of weather, spread of trajectories across repeats | `multidomain_weather_change`, `underwater_survey_date`, `aerial_surface_wakes`, 3 runs each; `multidomain_seed1`, `3`, `4` for the other seas | `*_r*/csv/*0.csv`, `*_r*/waves/wave_rays.csv` | `multi_domain.csv`, `numbers.json` |
| Vehicle heave against the water across Beaufort forces; step needed | `sea_state_force01`...`12` | `sea_state_force*/`, `sea_state_force*_dt0.1/` | `sea_states.csv` |
| Discretisation of the sea | `wave_sensitivity_*` | `wave_sensitivity_*/` | `wave_sensitivity.csv` |
| Rendered water against vehicle heave: shared sea, native ocean, independent phases | `images_shared_sea`, `images_native_sea`, `images_separate_seas`, 3 runs each | `*_r*/probes.csv`, logged by the renderer | `images.csv`, `eval_render.pdf` |
| Same comparison at forces 3, 5 and 7, five seeds per condition | `images_{shared,native,separate}_force{3,5,7}_seed{1..5}` | `*_r1/probes.csv` | `images_by_force.csv`, `eval_seas.pdf` |
| Rendered water against vehicle heave through a change of weather | `images_shared_change`, 3 runs | `*_r*/probes.csv` | `images_change.csv` |
| Rendered water against the exact sum of the components | `images_shared_sea`, 3 runs | `*_r*/probes.csv`, `*_r*/waves/wave_rays.csv` | `render_error.csv` |
| Cause of that difference, with a texel of 1 m | `images_shared_sea` with `EXTRA_PLAYER_ARGS='-xdynWaveRegion 1024 -xdynWaveProbe 1'` | `render_1m_texel_r1/` | `xdyn_wave_probe.txt` in that folder |
| One mission for three domains, the Beaufort force alone changing | `team_force2_seed1`...`team_force7_seed3` | `*/csv/*0.csv` | `team_sweep.csv`, `eval_team.pdf` |
| Underwater drift against the recorded current | `current_drift_date`, 3 runs | `*_r*/csv/mine_*m0.csv`, `*_r*/waves/current_profile.csv` | `current_drift.csv` |
| One turbine from three cameras at one instant | `images_three_domains`, run 1 | its bag (`three_cameras.py <bag> 20 results`) | `cameras_*.jpg`, `cameras.csv` |
| Each image against its nearest ground-truth pose | `images_shared_sea` | `*_r*/image_pairs.csv` (`bag_streams.py`) | `numbers.json` |
| Navigation replaced by an EKF, which `run.sh` starts next to the scenario (`ekf_wamv.yaml`) | `nav_reference` (3 runs), `nav_ekf_seed1`...`3` | `*/csv/wamv_xdyn0.csv`, `*/nav_error.csv` | `navigation.csv` |
| Guidance replaced, line of sight against pure pursuit, under water on five dates and in the air | `rov_turns_*`, 3 runs on the first date and one on each of `_date2`...`_date5`; `x500_turns_*`, 3 runs each | `*/csv/*0.csv` | `guidance.csv` |
| One dataset with a camera per domain | `images_three_domains`, 3 runs | `*_r*/streams.csv`, `*_r*/image_pairs.csv` | `three_domains.csv` |
| Real-time factor, CPU and memory | every launcher run; `images_shared_sea_nobag` for the cost of recording | `*/rtf.txt` (`rtf_from_bag.py`), `*/load.csv` (`load_sampler.py`) | `numbers.json` |
| Current profile through the change of weather (figure of the environment model) | `current_profile_change` | `csv/mine_*m0.csv` | `current_profile.csv`, `current_profile.pdf` |

## What each measure means

- **Correlation**: 1 when two curves rise and fall together, 0 when unrelated.
- **RMS difference**: root mean square of the water rendered under the vehicle minus the vehicle's heave.
- **Independent phases**: solver and renderer use the same components, the renderer with phases of its own (`"shared": false`).
- **Native ocean**: the player draws HDRP's own swell, its wind set from the same significant wave height and direction (`-nativeOcean`, added by `run.sh` to `images_native_*`); the scenario file is that of the shared sea.
- **Paired seeds**: for one seed and one force, the runs differ only by what the renderer draws. A seed is one independent repeat; the samples of a run are not.
- **Team sweep, quadrotor**: distance to the path on the legs between turbines; PX4 flies the 600 m return leg point to point from the end of a U-turn, so its error reflects the turn. `team_sweep.csv` also gives the mean over every leg.
- **Spread**: largest distance between the positions of one vehicle in two repeats of a scenario, at the same simulation time.
- **Real-time factor**: simulation time over wall-clock time, lowest over 10 s windows after the first 20 s.
- **Distance to the path**: mean cross-track error while the WAM-V follows its path.

## The sea in detail

The article gives the wave elevation and the resolution; the rest is here and in `lotusim_sdk/waves.py`. A weather entry gives the significant height H_s, the peak period T_p and a mean direction. The sea uses a JONSWAP spectrum S (peak factor 3.3) over 32 frequency bins in [0.5, 3] w_p, with w_p = 2 pi / T_p, and a cos-2s directional law Theta (exponent s = 2) over 8 sectors. A cell of size dw dpsi gives one component of amplitude a_n = sqrt(2 S(w_n) Theta(psi_n) dw dpsi), at a random position inside the cell. Components are kept, largest first, down to 99 % of the energy, then scaled to H_s. The wave number is k_n = w_n^2 / g in deep water. Up to hurricane force the steepest component stays within the small-slope range of linear theory (`sea_states_max_steepness` in `results/numbers.tex`). `results/wave_sensitivity.csv` gives the response of a drifting WAM-V at half and twice this resolution.

## Data sources

`weather_cache/` holds values of the E.U. Copernicus Marine Service: waves from GLOBAL_ANALYSISFORECAST_WAV_001_027,
currents from GLOBAL_ANALYSISFORECAST_PHY_001_024 and wind from WIND_GLO_PHY_L4_NRT_012_004. This study has been
conducted using E.U. Copernicus Marine Service Information.

## Licence

[EPL-2.0](LICENSE), matching LOTUSim.
