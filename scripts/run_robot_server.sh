#!/usr/bin/env bash
# Intel NUC deployment wrapper. Build/pull once; normal startup is offline.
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
        "${compose[@]}" build robot_base
        "${compose[@]}" pull micro_ros_agent
        ;;
    start) "${compose[@]}" up -d --no-build --pull never ;;
    stop) "${compose[@]}" down ;;
    status) "${compose[@]}" ps ;;
    logs) "${compose[@]}" logs -f ;;
    config) "${compose[@]}" config ;;
    *) echo 'Usage: bash scripts/run_robot_server.sh {build|start|stop|status|logs|config}' >&2; exit 2 ;;
esac
