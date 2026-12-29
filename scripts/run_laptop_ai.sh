#!/usr/bin/env bash
# Remote robot client. Never starts hardware drivers on the laptop.
# Modes: receive (RGB-D), perception (YOLO), vlmrl / vlmdwa (full control).
set -Eeuo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
profile="${1:-}"
robot_ip="${2:-}"
usage() {
    echo 'Usage: bash scripts/run_laptop_ai.sh {receive|perception|vlmrl|vlmdwa} ROBOT_IP [--model-path FILE] [--yolo-model PATH] [--vlm-model DIR] [--port PORT] [--dry-run]'
}
case "$profile" in receive|perception|vlmrl|vlmdwa) ;; *) usage >&2; exit 2 ;; esac
[[ "$robot_ip" =~ ^[a-zA-Z0-9][a-zA-Z0-9.-]*$ ]] || { usage >&2; exit 2; }
shift 2
port=5555
model_path=""
[[ "$profile" != vlmrl ]] || model_path="${MODEL_PATH:-}"
yolo_model="${YOLO_MODEL_PATH:-$workspace_dir/artifacts/yolo/yolo26n-pose_openvino_model}"
vlm_model="${VLM_MODEL_PATH:-}"
dry_run=false
while (($#)); do
    case "$1" in
        --model-path|--yolo-model|--vlm-model|--port)
            (($# >= 2)) || { usage >&2; exit 2; }
            case "$1" in
                --model-path) model_path="$2" ;;
                --yolo-model) yolo_model="$2" ;;
                --vlm-model) vlm_model="$2" ;;
                --port) port="$2" ;;
            esac
            shift 2 ;;
        --dry-run) dry_run=true; shift ;;
        *) usage >&2; exit 2 ;;
    esac
done
# Non-RL modes must not inherit an old checkpoint/config from the terminal
# or an irrelevant --model-path option.
[[ "$profile" == vlmrl ]] || model_path=""
[[ "$port" =~ ^[1-9][0-9]{0,4}$ ]] && ((port <= 65535)) || { echo 'Invalid TCP port' >&2; exit 2; }
# Positive wall-clock seconds allowed for sensors or each model to become ready.
startup_timeout="${STARTUP_TIMEOUT_SECONDS:-600}"
[[ "$startup_timeout" =~ ^[1-9][0-9]*$ ]] || exit 2
ok() {
    if [[ -t 1 ]]; then printf '\033[32m[OK]\033[0m %s\n' "$*"; else printf '[OK] %s\n' "$*"; fi
}
fail() {
    if [[ -t 2 ]]; then printf '\033[31m[FAIL]\033[0m %s\n' "$*" >&2; else printf '[FAIL] %s\n' "$*" >&2; fi
    exit 1
}
if [[ "$dry_run" != true ]]; then
    [[ -f /opt/ros/humble/setup.bash && -f "$workspace_dir/install/setup.bash" ]] ||
        fail 'Source/build prerequisites missing: ROS Humble and workspace install/setup.bash are required.'
    set +u
    source /opt/ros/humble/setup.bash
    source "$workspace_dir/install/setup.bash"
    set -u
    camera_share="$(ros2 pkg prefix social_camera_zmq)/share/social_camera_zmq"
    perception_share="$(ros2 pkg prefix social_perception)/share/social_perception"
else
    camera_share="$workspace_dir/social_camera_zmq"
    perception_share="$workspace_dir/social_perception"
fi
cd "$workspace_dir"
# Match robot_base/micro_ros_agent. The camera driver stays on private domain 99.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$workspace_dir/docker/.fastrtps.xml"
export PYTHONUNBUFFERED=1
receiver_cmd=(ros2 run social_camera_zmq zmq_camera_receiver.py --ros-args
    --params-file "$camera_share/config/laptop_rgbd.yaml"
    -p "connect_endpoint:=tcp://$robot_ip:$port"
    -p output_depth_topic:=/camera/aligned_depth_to_color/image_raw
    -p output_depth_camera_info_topic:=/camera/aligned_depth_to_color/camera_info)
perception_cmd=(ros2 launch social_perception social_vlm_perception.launch.py
    "config_file:=$perception_share/config/social_vlm_perception_real.yaml"
    "yolo_model_path:=$yolo_model")
vlm_cmd=(ros2 run social_perception social_vlm_interaction.py --ros-args -p "vlm_profile:=$profile")
[[ -z "$vlm_model" ]] || vlm_cmd+=(-p "vlm_base_model:=$vlm_model")
if [[ "$profile" == vlmrl ]]; then
    controller_cmd=(ros2 launch social_rl rl_agent.launch.py "model_path:=$model_path" sim:=false)
else
    controller_cmd=(ros2 launch linorobot2_navigation vlm_dwa_baseline.launch.py)
fi
stages=(receiver)
[[ "$profile" == receive ]] || stages+=(perception)
if [[ "$profile" == vlmrl || "$profile" == vlmdwa ]]; then stages+=(vlm controller); fi
if [[ "$dry_run" == true ]]; then
    printf 'ROS_DOMAIN_ID=%s ROS_LOCALHOST_ONLY=0\n' "$ROS_DOMAIN_ID"
    for stage in "${stages[@]}"; do
        declare -n command_ref="${stage}_cmd"
        printf '%s: ' "$stage"; printf '%q ' "${command_ref[@]}"; printf '\n'
        unset -n command_ref
    done
    exit 0
fi
if [[ "$profile" == vlmrl || "$profile" == vlmdwa ]]; then
    config_name=social_vlm_interaction_real.yaml
    [[ "$profile" != vlmdwa ]] || config_name=vlm_dwa_vlm.yaml
    if [[ -z "$vlm_model" ]]; then
        vlm_model="$(python3 - "$perception_share/config/$config_name" <<'PY'
import sys
import yaml
with open(sys.argv[1], encoding='utf-8') as stream:
    print(yaml.safe_load(stream)['social_vlm_interaction']['ros__parameters']['vlm_base_model'])
PY
)"
    fi
fi
for utility in setsid timeout flock; do command -v "$utility" >/dev/null || fail "Missing $utility"; done
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/vlm_laptop_${UID}_${ROS_DOMAIN_ID}.lock"
flock -n 9 || fail 'Another laptop pipeline already owns this ROS domain.'
if [[ "$profile" == vlmrl || "$profile" == vlmdwa ]]; then
    # Share ownership with run_rl_real.sh; perception-only sessions may coexist
    # with a separately started RL controller.
    exec 8>"${XDG_RUNTIME_DIR:-/tmp}/vlm_controller_${UID}_${ROS_DOMAIN_ID}.lock"
    flock -n 8 || fail 'Another controller already owns this ROS domain.'
fi
log_dir="$workspace_dir/log/laptop_ai_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$log_dir"
pids=()
names=()
warmup_pid=""
cleanup() {
    trap - EXIT
    trap '' INT TERM
    local signal i
    if [[ -n "$warmup_pid" ]]; then
        kill -TERM "$warmup_pid" 2>/dev/null || true
        wait "$warmup_pid" 2>/dev/null || true
    fi
    for signal in INT TERM KILL; do
        for ((i=${#pids[@]}-1; i>=0; i--)); do
            kill -"$signal" -- "-${pids[i]}" 2>/dev/null || true
        done
        case "$signal" in INT) sleep 3 ;; TERM) sleep 1 ;; esac
    done
    for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
    echo "Stopped laptop pipeline. Logs: $log_dir"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
check_all() {
    local i
    for i in "${!pids[@]}"; do
        if ! kill -0 "${pids[i]}" 2>/dev/null ||
            grep -Eq 'process has died|Traceback \(most recent call last\)|CUDA out of memory|Failed to initialize QwenLoraBackend' "$log_dir/${names[i]}.log"; then
            tail -n 25 "$log_dir/${names[i]}.log" >&2
            fail "${names[i]} failed"
        fi
    done
}
start() {
    local name="$1"; shift
    setsid "$@" >"$log_dir/$name.log" 2>&1 9>&- &
    pids+=("$!"); names+=("$name")
    echo "[START] $name: $log_dir/$name.log"
}
wait_log() {
    local name="$1" marker="$2" deadline=$((SECONDS + startup_timeout))
    while ((SECONDS < deadline)); do
        check_all
        if grep -Fq "$marker" "$log_dir/$name.log"; then return; fi
        sleep 1
    done
    fail "$name readiness timeout; inspect $log_dir/$name.log"
}
# The probe only reads data. The parent continues supervising model processes
# while the probe waits for sensors and the final 2.0 s stability hold.
run_warmup() {
    local -a probe_cmd=(python3 "$workspace_dir/scripts/laptop_warmup.py" "$@")
    if [[ "$1" == static ]]; then
        probe_cmd=(timeout --foreground --kill-after=2s "${startup_timeout}s" "${probe_cmd[@]}")
    fi
    "${probe_cmd[@]}" <&0 8>&- 9>&- &
    warmup_pid=$!
    while kill -0 "$warmup_pid" 2>/dev/null; do
        check_all
        sleep 0.2
    done
    local status=0
    wait "$warmup_pid" || status=$?
    warmup_pid=""
    ((status == 0)) || fail "Warm-up failed; controller was not started. Logs: $log_dir"
}
warmup_args=(--profile "$profile" --timeout "$startup_timeout"
    --yolo-model "$yolo_model" --vlm-model "$vlm_model" --model-path "$model_path")
confirm_flags=(--confirm)
if [[ "${WARMUP_REQUIRE_ENTER:-0}" == "1" ]]; then
    confirm_flags+=(--require-enter)
fi
run_warmup static "${warmup_args[@]}"
start receiver "${receiver_cmd[@]}"
run_warmup live "${warmup_args[@]}"
if [[ "$profile" != receive ]]; then
    start perception "${perception_cmd[@]}"
    wait_log perception 'SẴN SÀNG: camera + YOLO hoạt động'
    ok 'YOLO model loaded and first RGB frame processed.'
fi
if [[ "$profile" == vlmrl || "$profile" == vlmdwa ]]; then
    start vlm "${vlm_cmd[@]}"
    wait_log vlm 'VLM ready via Unsloth:'
    ok 'VLM backend and local weights loaded.'
    run_warmup live "${warmup_args[@]}" --with-perception --with-vlm "${confirm_flags[@]}"
    check_all
    start controller "${controller_cmd[@]}"
    echo '[STARTED] Set initial pose and goal in RViz. Commands return to robot over ROS 2.'
elif [[ "$profile" == perception ]]; then
    run_warmup live "${warmup_args[@]}" --with-perception "${confirm_flags[@]}"
else
    run_warmup live "${warmup_args[@]}" "${confirm_flags[@]}"
fi
echo "Logs: $log_dir; Ctrl+C stops laptop processes. Robot server remains running."
while true; do check_all; sleep 2; done
