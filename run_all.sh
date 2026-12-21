#!/bin/bash
# The launcher runs, one after the other: about 11 h. Then: python3 analyze.py
# The sea states run in the solver alone: python3 run_sea_states.py 0.05 300, then 0.1 300, in the environment of env.sh.
cd "$(dirname "$0")"
for r in 1 2 3; do ./run.sh multidomain_weather_change 320 $r; done
for s in 1 3 4; do ./run.sh multidomain_seed$s 320 1; done
for r in 1 2 3; do ./run.sh underwater_survey_date 260 $r; ./run.sh aerial_surface_wakes 260 $r; done
for r in 1 2 3; do ./run.sh images_shared_sea 330 $r; ./run.sh images_separate_seas 330 $r; ./run.sh images_native_sea 330 $r; done
./run.sh images_shared_sea_nobag 330 1
for r in 1 2 3; do ./run.sh images_shared_change 330 $r; done
for r in 1 2 3; do ./run.sh nav_reference 260 $r; ./run.sh nav_ekf_seed$r 260; done
for r in 1 2 3; do ./run.sh rov_turns_los 300 $r; ./run.sh rov_turns_pure_pursuit 300 $r; done
for r in 1 2 3; do ./run.sh rov_turns_ilos 300 $r; done
for i in 2 3 4 5; do ./run.sh rov_turns_los_date$i 300 1; ./run.sh rov_turns_pure_pursuit_date$i 300 1; ./run.sh rov_turns_ilos_date$i 300 1; done
for s in 1 2 3 4 5; do for m in wamv_los wamv_ilos nav_ekf_long_los nav_ekf_long_ilos; do ./run.sh ${m}_seed$s 340 1; done; done
for r in 1 2 3; do ./run.sh x500_turns_los 150 $r; ./run.sh x500_turns_pure_pursuit 150 $r; done
for r in 1 2 3; do ./run.sh images_three_domains 330 $r; done
for b in 2 3 4 5 6 7; do for s in 1 2 3; do ./run.sh team_force${b}_seed$s 300 1; done; done
for r in 1 2 3; do ./run.sh current_drift_date 260 $r; done
./run.sh current_profile_change 260 1
for b in 3 5 7; do for s in 1 2 3 4 5; do for c in shared separate native; do ./run.sh images_${c}_force${b}_seed$s 330 1; done; done; done
# The flight of each PX4 quadrotor on its own clock, from the log of PX4.
python3 px4_tracks.py data/multidomain_* data/aerial_surface_wakes_* data/team_force*
