#!/usr/bin/env bash
# Sequential real-robot startup; readiness uses sensor messages and model logs.
set -Eeuo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
base_port=/dev/ttyUSB1
lidar_port=/dev/ttyUSB0
model_path="${MODEL_PATH:-$HOME/social_rl_runs/20261216_120419_vlm_rl_walking/final_model.zip}"
# Wall-clock seconds per readiness check; positive integers, overridable via env.
startup_timeout="${STARTUP_TIMEOUT_SECONDS:-600}"
startup_pause="${STARTUP_PAUSE_SECONDS:-3}"
dry_run=false

usage() {
    echo "Usage: bash scripts/run_social_real.sh {vlmrl|vlmdwa} [--base-port DEVICE] [--lidar-port DEVICE] [--model-path FILE] [--dry-run]"
}
case "${1:-}" in
    vlmrl|vlmdwa) profile="$1"; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac
while (($#)); do
    case "$1" in
        --base-port|--lidar-port|--model-path)
            (($# >= 2)) || { usage >&2; exit 2; }
            case "$1" in
                --base-port) base_port="$2" ;;
                --lidar-port) lidar_port="$2" ;;
                --model-path) model_path="$2" ;;
            esac
            shift 2 ;;
        --dry-run) dry_run=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
[[ "$startup_timeout" =~ ^[1-9][0-9]*$ && "$startup_pause" =~ ^[0-9]+$ ]] || {
    echo 'STARTUP_TIMEOUT_SECONDS must be a positive integer; STARTUP_PAUSE_SECONDS must be a nonnegative integer.' >&2
    exit 2
}

bringup_cmd=(ros2 launch linorobot2_bringup bringup.launch.py
    "base_serial_port:=$base_port" "lidar_serial_port:=$lidar_port")
perception_cmd=(ros2 run social_perception social_vlm_perception.py)
vlm_cmd=(ros2 run social_perception social_vlm_interaction.py
    --ros-args -p "vlm_profile:=$profile")
if [[ "$profile" == vlmrl ]]; then
    controller_cmd=(ros2 launch social_rl rl_agent.launch.py "model_path:=$model_path")
else
    controller_cmd=(ros2 launch linorobot2_navigation vlm_dwa_baseline.launch.py)
fi
if [[ "$dry_run" == true ]]; then
    for name in bringup perception vlm controller; do
        declare -n command_ref="${name}_cmd"
        printf '%s: ' "$name"
        printf '%q ' "${command_ref[@]}"
        printf '\n'
        unset -n command_ref
    done
    exit 0
fi

fail() { echo "[FAIL] $*" >&2; exit 1; }
[[ -f /opt/ros/humble/setup.bash && -f "$workspace_dir/install/setup.bash" ]] ||
    fail 'ROS Humble or workspace install/setup.bash is missing.'
set +u
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
set -u
cd "$workspace_dir"
# Match the existing real-robot scripts and override empty sensor selectors.
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=1
export LINOROBOT2_LASER_SENSOR=ld19 LINOROBOT2_DEPTH_SENSOR=realsense
export PYTHONUNBUFFERED=1
for command_name in ros2 setsid timeout fuser; do
    command -v "$command_name" >/dev/null || fail "Missing command: $command_name"
done
[[ "$base_port" != "$lidar_port" ]] || fail 'Base and LiDAR ports must differ.'
for port in "$base_port" "$lidar_port"; do
    [[ -c "$port" && -r "$port" && -w "$port" ]] || fail "Serial device unavailable: $port"
    if fuser -s "$port" 2>/dev/null; then fail "Serial device is already in use: $port"; fi
done
if [[ "$profile" == vlmrl ]]; then
    [[ -f "$model_path" ]] || fail "Missing RL model: $model_path"
    [[ -f "$(dirname -- "$model_path")/env_config.yaml" ]] || fail 'Missing env_config.yaml beside RL model.'
fi
# Refuse duplicate pipelines so readiness cannot be satisfied by older nodes.
nodes="$(timeout 10s ros2 node list)" || fail 'Cannot inspect existing ROS nodes.'
for node in /micro_ros_agent /LD19 /ld19 /camera /camera/camera \
            /ekf_filter_node /social_vlm_perception /social_vlm_interaction \
            /social_rl_agent /social_rl_constraint_field /vlm_dwa_replanner /amcl /controller_server; do
    if [[ $'\n'"$nodes"$'\n' == *$'\n'"$node"$'\n'* ]]; then
        fail "Node already running: $node; stop the older pipeline first."
    fi
done

log_dir="$workspace_dir/log/social_real_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$log_dir"
declare -a pids=() names=()
cleanup() {
    trap - EXIT
    trap '' INT TERM
    local signal i
    # Each launcher owns a separate process group. Stop controllers first.
    for signal in INT TERM KILL; do
        for ((i=${#pids[@]}-1; i>=0; i--)); do
            kill -"$signal" -- "-${pids[i]}" 2>/dev/null || true
        done
        case "$signal" in INT) sleep 5 ;; TERM) sleep 2 ;; esac
    done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
    echo "Stopped. Logs: $log_dir"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

check_all() {
    local i
    for i in "${!pids[@]}"; do
        if ! kill -0 "${pids[i]}" 2>/dev/null ||
                grep -Eq 'process has died|Traceback \(most recent call last\)|Failed to initialize QwenLoraBackend|CUDA out of memory' \
                "$log_dir/${names[i]}.log"; then
            tail -n 35 "$log_dir/${names[i]}.log" >&2
            fail "${names[i]} failed. Logs: $log_dir"
        fi
    done
}
start() {
    local name="$1"
    shift
    setsid "$@" >"$log_dir/$name.log" 2>&1 </dev/null &
    pids+=("$!")
    names+=("$name")
    echo "[START] $name; log: $log_dir/$name.log"
}
wait_topic() {
    local topic="$1" field="$2" expected="${3:-}" output
    local deadline=$((SECONDS + startup_timeout))
    echo "[WAIT] $topic"
    while ((SECONDS < deadline)); do
        check_all
        if output="$(timeout 4s ros2 topic echo "$topic" --once --field "$field" \
                --qos-reliability best_effort --no-lost-messages 2>/dev/null)"; then
            if [[ -n "$output" && ( -z "$expected" || $'\n'"$output"$'\n' == *$'\n'"$expected"$'\n'* ) ]]; then
                echo "[READY] $topic"
                return
            fi
        fi
        sleep 1
    done
    fail "No valid message on $topic after ${startup_timeout}s. Logs: $log_dir"
}
wait_log() {
    local name="$1" marker="$2" deadline=$((SECONDS + startup_timeout))
    echo "[WAIT] $name"
    while ((SECONDS < deadline)); do
        check_all
        if grep -Fq "$marker" "$log_dir/$name.log"; then
            echo "[READY] $name"
            sleep "$startup_pause"
            return
        fi
        sleep 1
    done
    tail -n 35 "$log_dir/$name.log" >&2
    fail "$name not ready after ${startup_timeout}s. Logs: $log_dir"
}

echo "Profile: $profile; logs: $log_dir; Ctrl+C stops this pipeline."
start bringup "${bringup_cmd[@]}"
wait_topic /odom/unfiltered header.frame_id
wait_topic /odom header.frame_id odom
wait_topic /scan header.frame_id laser
wait_topic /camera/color/image_raw encoding rgb8
wait_topic /camera/aligned_depth_to_color/image_raw encoding 16UC1
wait_topic /camera/color/camera_info header.frame_id
start perception "${perception_cmd[@]}"
wait_log perception 'SẴN SÀNG: camera + YOLO hoạt động'
start vlm "${vlm_cmd[@]}"
wait_log vlm 'VLM ready via Unsloth:'
start controller "${controller_cmd[@]}"
if [[ "$profile" == vlmrl ]]; then
    wait_log controller 'Waiting on /rl_goal_pose.'
fi
echo '[STARTED] Set the robot pose with RViz 2D Pose Estimate, then select a goal.'
# DWA already gates Nav2 startup on localization inside its own launch file.
while true; do check_all; sleep 2; done
