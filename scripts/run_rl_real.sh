#!/usr/bin/env bash
# Run the real-robot RL launch with the same ROS network settings as laptop AI.
set -Eeuo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if (($# != 1)); then
    echo 'Usage: bash scripts/run_rl_real.sh /path/to/final_model.zip' >&2
    exit 2
fi
model_path="$1"
[[ -f "$model_path" ]] || { echo "Missing RL model: $model_path" >&2; exit 1; }
[[ -f /opt/ros/humble/setup.bash && -f "$workspace_dir/install/setup.bash" ]] || {
    echo 'ROS Humble and the built workspace install/setup.bash are required.' >&2
    exit 1
}

set +u
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$workspace_dir/docker/.fastrtps.xml"

[[ -t 0 ]] || {
    if [[ -t 2 ]]; then printf '\033[31m[FAIL]\033[0m Warm-up requires an interactive terminal.\n' >&2
    else printf '[FAIL] Warm-up requires an interactive terminal.\n' >&2; fi
    exit 1
}
# This limit applies only to diagnostic waiting, not robot velocity/safety limits.
startup_timeout="${STARTUP_TIMEOUT_SECONDS:-600}"
warmup_args=(--profile rl --model-path "$model_path" --timeout "$startup_timeout")
timeout --foreground --kill-after=2s "${startup_timeout}s" \
    python3 "$workspace_dir/scripts/laptop_warmup.py" static "${warmup_args[@]}"
python3 "$workspace_dir/scripts/laptop_warmup.py" live "${warmup_args[@]}" \
    --with-perception --with-vlm --confirm

exec ros2 launch social_rl rl_agent.launch.py "model_path:=$model_path" sim:=false
