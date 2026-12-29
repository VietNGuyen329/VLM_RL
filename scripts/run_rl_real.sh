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

command -v flock >/dev/null || { echo '[FAIL] Missing flock' >&2; exit 1; }
# Hold the controller lock through warm-up and exec, so concurrent starts
# cannot both pass the ROS publisher check before either controller appears.
exec 8>"${XDG_RUNTIME_DIR:-/tmp}/vlm_controller_${UID}_${ROS_DOMAIN_ID}.lock"
flock -n 8 || { echo '[FAIL] Another controller already owns this ROS domain.' >&2; exit 1; }

# This limit applies only to diagnostic waiting, not robot velocity/safety limits.
startup_timeout="${STARTUP_TIMEOUT_SECONDS:-600}"
warmup_args=(--profile rl --model-path "$model_path" --timeout "$startup_timeout")
confirm_flags=(--confirm)
if [[ "${WARMUP_REQUIRE_ENTER:-0}" == "1" ]]; then
    confirm_flags+=(--require-enter)
fi
timeout --foreground --kill-after=2s "${startup_timeout}s" \
    python3 "$workspace_dir/scripts/laptop_warmup.py" static "${warmup_args[@]}" 8>&-
python3 "$workspace_dir/scripts/laptop_warmup.py" live "${warmup_args[@]}" \
    --with-perception --with-vlm "${confirm_flags[@]}" 8>&-

exec ros2 launch social_rl rl_agent.launch.py "model_path:=$model_path" sim:=false
