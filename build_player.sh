#!/bin/bash
# Build the Unity player of the image runs from the committed renderer, in batch mode (about 1 h).
# usage: build_player.sh [unity editor path]; the player goes to $UNITY_PLAYER_DIR of env.sh.
set -eu
HERE=$(cd "$(dirname "$0")" && pwd); source "$HERE/env.sh"
UNITY=${1:-$HOME/Unity/Hub/Editor/6000.6.6f1/Editor/Unity}
WT=$HOME/worktrees/energy-$ENERGY_COMMIT
[ -d "$WT" ] || git -C "$ENERGY" worktree add --detach "$WT" "$ENERGY_COMMIT"
git -C "$WT" lfs pull
# Reusing an import cache of the same editor saves most of the hour.
if [ ! -d "$WT/Library" ] && [ -d "$ENERGY/Library" ]; then cp -r "$ENERGY/Library" "$WT/Library"; fi
mkdir -p "$WT/Assets/Editor" "$UNITY_PLAYER_DIR"
cp "$HERE/env/BuildPlayer.cs" "$WT/Assets/Editor/BuildPlayer.cs"
BUILD_PLAYER_OUT=$UNITY_PLAYER_DIR/LOTUSimEnergy.x86_64 "$UNITY" -batchmode -nographics -quit -projectPath "$WT" \
  -buildTarget Linux64 -executeMethod BuildPlayer.Build -logFile "$UNITY_PLAYER_DIR/build.log"
git -C "$ENERGY" worktree remove --force "$WT"
echo "player built from $ENERGY_COMMIT: $UNITY_PLAYER_DIR"
