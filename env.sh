# Where the clones of the repositories are on this machine (versions in README.md). Override any path before running.
export CORE=${CORE:-$HOME/lotusim_ws/src/LOTUSim}                                      # LOTUSim v1.3.1; its flake.lock pins lxdyn
export GENERIC=${GENERIC:-$HOME/LOTUSim-generic-scenario}                              # LOTUSim-generic-scenario, main
export ENERGY=${ENERGY:-$HOME/LOTUSim-Energy}
export ENERGY_COMMIT=${ENERGY_COMMIT:-main}                                            # renderer of the image runs, see README.md
export UNITY_PLAYER_DIR=${UNITY_PLAYER_DIR:-$HOME/builds/unity_energy_$ENERGY_COMMIT}  # made by build_player.sh
EXPERIMENTS=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# The simulator's environment, with the local core clone. git+file copies only the committed files of the core
# into the nix store; path: would copy build/ and install/ (2 GB) at every change.
nix_shell() { (cd "$GENERIC" && nix develop "path:$EXPERIMENTS/env" --no-write-lock-file --override-input lotusim "git+file://$CORE" \
  --command "$@"); }
