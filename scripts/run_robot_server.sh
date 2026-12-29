#!/usr/bin/env bash
# Raspberry Pi 5 ARM64 deployment. Build/pull once; startup stays offline.
set -Eeuo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
env_file="${ROBOT_ENV_FILE:-$workspace_dir/docker/.env.robot}"
if [[ ! -f "$env_file" ]]; then
    env_file="$workspace_dir/docker/.env.robot.example"
fi
compose=(docker compose --env-file "$env_file" -f "$workspace_dir/docker/docker-compose.robot.yaml")
fail() {
    if [[ -t 2 ]]; then
        printf '\033[31m[FAIL] %s\033[0m\n' "$*" >&2
    else
        printf '[FAIL] %s\n' "$*" >&2
    fi
}
case "${1:-start}" in
    build)
        # Network access belongs to preparation, never normal robot startup.
        if ! docker buildx inspect | grep -q 'linux/arm64'; then
            fail 'Builder cannot execute ARM64. Run build on the Pi or use an ARM64-capable Buildx builder.'
            exit 1
        fi
        "${compose[@]}" build robot_base
        "${compose[@]}" pull micro_ros_agent
        ;;
    start)
        host_architecture="$(docker info --format '{{.Architecture}}')" || {
            fail 'Cannot access Docker daemon; check Docker service and account permissions.'
            exit 1
        }
        case "$host_architecture" in
            aarch64|arm64) ;;
            *) fail 'Start this robot host on the ARM64 Pi, not the amd64 laptop.'; exit 1 ;;
        esac
        # Check every selected image, including env overrides, before starting
        # any service. An old NUC bundle must never be accepted as a Pi bundle.
        images="$("${compose[@]}" config --images)"
        while IFS= read -r image; do
            architecture="$(docker image inspect "$image" --format '{{.Architecture}}')" || {
                fail "Missing image $image; build on Pi or load an ARM64 bundle first."
                exit 1
            }
            [[ "$architecture" == arm64 ]] || {
                fail "$image is $architecture; Pi requires arm64. Do not load the NUC bundle."
                exit 1
            }
        done <<< "$images"
        # This timeout only bounds read-only readiness checks, never motor control.
        python3 "$workspace_dir/scripts/robot_server_check.py" \
            --env-file "$env_file" \
            --compose-file "$workspace_dir/docker/docker-compose.robot.yaml" \
            --timeout "${SERVER_STARTUP_TIMEOUT_SECONDS:-120}"
        ;;
    stop) "${compose[@]}" down ;;
    status) "${compose[@]}" ps ;;
    logs) "${compose[@]}" logs -f ;;
    config) "${compose[@]}" config ;;
    *) echo 'Usage: bash scripts/run_robot_server.sh {build|start|stop|status|logs|config}' >&2; exit 2 ;;
esac
