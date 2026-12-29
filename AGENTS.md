# Repository Guidelines

ROS 2 Humble workspace for linorobot2 social navigation (`linorobot2_*`, `social_perception/`, `social_navigation/`, `social_rl/`).

## Build & Test
```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to social_navigation
source install/setup.bash
python3 -m unittest discover -s social_perception/test
```
Use `--packages-select <pkg>` for isolated C++ rebuilds. No hard-coded workstation paths or runtime downloads.

## Style
- Python: 4 spaces, PEP 8 (`snake_case` functions/files/params, `PascalCase` classes); launch files `<feature>.launch.py`; YAML under `<pkg>/config/`.
- C++: C++17 with `-Wall -Wextra -Wpedantic`; `snake_case` members/methods; headers in `include/`.
- Comments (English, concise): document non-obvious math, TF/frame/unit assumptions, velocity/costmap safety constraints, and new ROS parameters (unit, range, default, effect).

## Change Control & Safety
- Default to analysis/explanation only; do not edit unless explicitly asked.
- Before editing, state the approach and exact files to change. Make the smallest focused change.
- Do not touch unrelated files, deps, lockfiles, CI, Docker, ROS env, manifests, launch/config, URDF/Xacro, Nav2 params, costmap, safety limits, or worlds without explicit confirmation.
- Never run destructive commands (`rm -rf`, `git reset --hard`, `git clean -fd`, force-push) or overwrite user changes.
- Ask if ambiguous, multi-package, or behavior-changing.
- After editing, list modified files and actual build/tests run; never claim unrun tests passed.
