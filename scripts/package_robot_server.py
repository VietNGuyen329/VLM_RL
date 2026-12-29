#!/usr/bin/env python3
"""Bundle the prepared amd64 images and launch files for offline NUC deployment."""

import argparse
from pathlib import Path
import subprocess
import tarfile
import tempfile


ROOT = Path(__file__).resolve().parents[1]
IMAGES = ('vlm-social-nav-robot:nuc', 'microros/micro-ros-agent:humble')
FILES = (
    'scripts/run_robot_server.sh',
    'docker/docker-compose.robot.yaml',
    'docker/.env.robot.example',
    'docker/.fastrtps.xml',
    'docs/DEPLOY_INTEL_NUC.md',
    'docs/RUN_ROBOT_AND_LAPTOP.md',
)
README = """Intel NUC / Linux amd64 — offline robot server

1. Install Docker Engine + Compose on the NUC beforehand.
2. Extract this archive into a new directory and enter that directory.
3. docker load -i robot-images.tar
4. cp docker/.env.robot.example docker/.env.robot
5. Edit MCU/LiDAR serial paths and camera calibration settings in that file.
6. bash scripts/run_robot_server.sh start

Inspect: bash scripts/run_robot_server.sh logs
Stop:    bash scripts/run_robot_server.sh stop

This bundle contains prebuilt images, not sources for rebuilding them.
Use the full repository for `run_robot_server.sh build`.
See docs/DEPLOY_INTEL_NUC.md for deployment steps.
See docs/RUN_ROBOT_AND_LAPTOP.md for robot and laptop commands.
The laptop needs its own workspace, AI dependencies and local model files.
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New .tar.gz file; never overwrite')
    args = parser.parse_args()
    for image in IMAGES:
        architecture = subprocess.check_output(
            ['docker', 'image', 'inspect', '--format', '{{.Architecture}}', image],
            text=True).strip()
        if architecture != 'amd64':
            parser.error(f'{image} must be amd64, got {architecture}')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation protects an earlier deployment bundle from replacement.
    with args.output.open('xb') as output:
        with tempfile.TemporaryDirectory(prefix='robot-nuc-package-') as temporary:
            image_tar = Path(temporary) / 'robot-images.tar'
            subprocess.run(['docker', 'save', '-o', str(image_tar), *IMAGES], check=True)
            readme = Path(temporary) / 'START_HERE.txt'
            readme.write_text(README, encoding='utf-8')
            with tarfile.open(fileobj=output, mode='w:gz', compresslevel=1) as archive:
                archive.add(image_tar, arcname='robot-images.tar')
                archive.add(readme, arcname='START_HERE.txt')
                for filename in FILES:
                    archive.add(ROOT / filename, arcname=filename)
    print(f'Created {args.output.resolve()}')


if __name__ == '__main__':
    main()
