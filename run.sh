#!/bin/bash
# usage: run.sh <scenario name> <seconds> [repeat]. One run of the launcher; its files go to data/<scenario name>_r<repeat>/.
# The launcher kills every simulation of the machine at its start: run one at a time, on an idle machine.
set -u
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/env.sh"
NAME=$1; DUR=$2; REP=${3:-1}; CFG=$HERE/scenarios/$NAME.json; OUT=$HERE/data/${NAME}_r$REP
rm -rf "$OUT"; mkdir -p "$OUT"
EKF=""; [[ $NAME == nav_ekf_* ]] && EKF=1
NAVREC=""; [[ $NAME == nav_* ]] && NAVREC=1
[[ $NAME == images_native_* ]] && EXTRA_PLAYER_ARGS="${EXTRA_PLAYER_ARGS:-} -nativeOcean"
nix_shell bash -c "
  export ROS_IP=127.0.0.1 LOTUSIM_WEATHER_CACHE=$HERE/weather_cache UNITY_EXE_DIR=$UNITY_PLAYER_DIR
  export UNITY_EXTRA_ARGS='-screen-fullscreen 0 -screen-width 1280 -screen-height 720 -autojoin -xdynHullProbe 0.5 -inspectionInterval 0.2 ${EXTRA_PLAYER_ARGS:-}'
  python3 $HERE/load_sampler.py $OUT/load.csv & LS=\$!
  timeout -s INT $DUR src/simulation_run/executable/scenario_launch.sh --config $CFG > $OUT/launch.log 2>&1 &
  LP=\$!
  source install/setup.bash
  sleep 15
  python3 $HERE/clock_log.py $OUT/clocks.csv & CL=\$!
  if [ -n '$EKF' ]; then
    AMENT_PREFIX_PATH=\$ROBOT_LOCALIZATION:\$AMENT_PREFIX_PATH LD_LIBRARY_PATH=\$ROBOT_LOCALIZATION/lib:\$LD_LIBRARY_PATH \\
      \$ROBOT_LOCALIZATION/lib/robot_localization/ekf_node --ros-args -r __node:=ekf_wamv \\
      --params-file $HERE/scenarios/ekf_wamv.yaml -r odometry/filtered:=/energy/wamv_xdyn0/navigation > $OUT/ekf.log 2>&1 &
    EP=\$!
  fi
  if [ -n '$NAVREC' ]; then
    python3 $HERE/record_navigation_error.py --out $OUT/nav_error.csv > $OUT/nav_recorder.log 2>&1 &
    RP=\$!
  fi
  wait \$LP
  kill -TERM \${RP:-} \${EP:-} 2>/dev/null; true
  kill \$LS \$CL 2>/dev/null
  B=\$(ls -td scenario_logs/*/ | head -1)bag
  if [ -d \$B ]; then cp \$B/metadata.yaml $OUT/bag_metadata.yaml; python3 $HERE/bag_streams.py \$B $OUT; python3 $HERE/rtf_from_bag.py \$B > $OUT/rtf.txt; fi
"
D=$(ls -td "$GENERIC"/scenario_logs/*/ | head -1)
cp -r "$D/csv" "$D/waves" "$OUT/" 2>/dev/null
rm -f "$OUT"/waves/*.y*ml
[[ -f "$D/unity_Player.log" ]] && { echo "t,name,east,north,hull_up,rendered_up,components_up" > "$OUT/probes.csv"
  sed -n 's/^\[WaterHullProbe\] \([0-9].*\)$/\1/p' "$D/unity_Player.log" >> "$OUT/probes.csv"; }
echo "$D" > "$OUT/run_dir"; echo "finished $NAME: $OUT"
