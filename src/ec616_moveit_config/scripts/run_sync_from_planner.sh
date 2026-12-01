#!/usr/bin/env bash
# Sync Arm Planner request JSON into running MoveIt/RViz (system Python 3.8).
set -euo pipefail

if [[ -n "${CONDA_PREFIX:-}" ]] && command -v conda >/dev/null 2>&1; then
  # shellcheck disable=SC1091
  eval "$(conda shell.bash hook 2>/dev/null)" || true
  conda deactivate 2>/dev/null || true
  while [[ -n "${CONDA_PREFIX:-}" ]]; do
    conda deactivate 2>/dev/null || break
  done
fi

export PATH="/usr/bin:/bin:/usr/sbin:/sbin:/opt/ros/foxy/bin"
PATH="$(echo "$PATH" | tr ':' '\n' | grep -vE 'miniconda|anaconda|conda' | paste -sd: -)"
export PATH
hash -r

set +u
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
WS_CANDIDATES=(
  "${EC616_MOVEIT_WS:-}"
  "$(cd "$(dirname "$0")/../../../.." && pwd)"
  /home/ubuntu/autodl-tmp/ec616_moveit_ws
)
for ws in "${WS_CANDIDATES[@]}"; do
  [[ -z "$ws" ]] && continue
  if [[ -f "$ws/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$ws/install/setup.bash"
    break
  fi
done
set -u

PY=/usr/bin/python3
SCRIPT="$(cd "$(dirname "$0")" && pwd)/sync_from_planner.py"
if [[ ! -f "$SCRIPT" ]]; then
  SCRIPT="$(ros2 pkg prefix ec616_moveit_config)/lib/ec616_moveit_config/sync_from_planner.py"
fi
export DISPLAY="${DISPLAY:-:0}"
exec "$PY" "$SCRIPT" "$@"
