#!/usr/bin/env bash
# Run plan_r5_demo.py with system Python 3.8 (ROS2 Foxy).
# Conda/miniconda Python 3.12 will break rclpy — this wrapper avoids that.
set -euo pipefail

# Leave conda base if active
if [[ -n "${CONDA_PREFIX:-}" ]] && command -v conda >/dev/null 2>&1; then
  # shellcheck disable=SC1091
  eval "$(conda shell.bash hook 2>/dev/null)" || true
  conda deactivate 2>/dev/null || true
  while [[ -n "${CONDA_PREFIX:-}" ]]; do
    conda deactivate 2>/dev/null || break
  done
fi

export PATH="/usr/bin:/bin:/usr/sbin:/sbin:/opt/ros/foxy/bin"
# Drop leftover conda entries
PATH="$(echo "$PATH" | tr ':' '\n' | grep -vE 'miniconda|anaconda|conda' | paste -sd: -)"
export PATH
hash -r

# ROS setup scripts reference optional unset vars — disable nounset while sourcing
set +u
# shellcheck disable=SC1091
source /opt/ros/foxy/setup.bash
# Prefer workspace overlay next to this package source, else install space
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
if ! "$PY" -c "import sys; assert sys.version_info[:2]==(3,8)" 2>/dev/null; then
  echo "error: need system Python 3.8 at /usr/bin/python3 (got $($PY -V 2>&1))" >&2
  echo "hint: conda deactivate && hash -r" >&2
  exit 2
fi

# Prefer script next to this wrapper (src or install) so edits apply without stale prefix
SCRIPT="$(cd "$(dirname "$0")" && pwd)/plan_r5_demo.py"
if [[ ! -f "$SCRIPT" ]]; then
  SCRIPT="$(ros2 pkg prefix ec616_moveit_config)/lib/ec616_moveit_config/plan_r5_demo.py"
fi

# Ensure DISPLAY for any child tooling; RViz itself is started by demo.launch
export DISPLAY="${DISPLAY:-:0}"

exec "$PY" "$SCRIPT" "$@"
