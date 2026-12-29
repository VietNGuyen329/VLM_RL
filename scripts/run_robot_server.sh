#!/usr/bin/env bash
# Raspberry Pi 5 ARM64 deployment. Build/pull once; startup stays offline.
set -Eeuo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
env_file="${ROBOT_ENV_FILE:-$workspace_dir/docker/.env.robot}"
if [[ ! -f "$env_file" ]]; then
    env_file="$workspace_dir/docker/.env.robot.example"
fi
compose=(docker compose --env-file "$env_file" -f "$workspace_dir/docker/docker-compose.robot.yaml")
case "${1:-start}" in
    build)
        # Network access belongs to preparation, never normal robot startup.
        if ! docker buildx inspect | grep -q 'linux/arm64'; then
            echo '[FAIL] Builder cannot execute ARM64. Run build on the Pi or use an ARM64-capable Buildx builder.' >&2
            exit 1
        fi
        "${compose[@]}" build robot_base
        "${compose[@]}" pull micro_ros_agent
        ;;
    start)
        case "$(docker info --format '{{.Architecture}}')" in
            aarch64|arm64) ;;
            *) echo '[FAIL] Start this robot host on the ARM64 Pi, not the amd64 laptop.' >&2; exit 1 ;;
        esac
        # Check every selected image, including env overrides, before starting
        # any service. An old NUC bundle must never be accepted as a Pi bundle.
        images="$("${compose[@]}" config --images)"
        while IFS= read -r image; do
            architecture="$(docker image inspect "$image" --format '{{.Architecture}}')" || {
                echo "[FAIL] Missing image $image; build on Pi or load an ARM64 bundle first." >&2
                exit 1
            }
            [[ "$architecture" == arm64 ]] || {
                echo "[FAIL] $image is $architecture; Pi requires arm64. Do not load the NUC bundle." >&2
                exit 1
            }
        done <<< "$images"
        "${compose[@]}" up -d --no-build --pull never
        ;;
    stop) "${compose[@]}" down ;;
    status) "${compose[@]}" ps ;;
    logs) "${compose[@]}" logs -f ;;
    config) "${compose[@]}" config ;;
    *) echo 'Usage: bash scripts/run_robot_server.sh {build|start|stop|status|logs|config}' >&2; exit 2 ;;
esac
