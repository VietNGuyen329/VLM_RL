#!/usr/bin/env python3
"""Bundle prepared ARM64 images and launch files for offline Raspberry Pi 5 deployment."""

import argparse
from pathlib import Path
import subprocess
import tarfile
import tempfile


ROOT = Path(__file__).resolve().parents[1]
IMAGES = ('vlm-social-nav-robot:pi5', 'microros/micro-ros-agent:humble')
FILES = (
    'scripts/run_robot_server.sh',
    'scripts/robot_server_check.py',
    'scripts/robot_server_probe.py',
    'docker/docker-compose.robot.yaml',
    'docker/.env.robot.example',
    'docker/.fastrtps.xml',
    'docs/DEPLOY_RASPBERRY_PI5.md',
    'docs/RUN_ROBOT_AND_LAPTOP.md',
)
README = """Raspberry Pi 5 8GB / Ubuntu 24.04 64-bit / ARM64 — offline robot server

1. Install Docker Engine + Compose on the Pi beforehand.
2. Extract this archive into a new directory and enter that directory.
3. docker load -i robot-images.tar
4. cp docker/.env.robot.example docker/.env.robot
5. Edit MCU/LiDAR serial paths and camera calibration settings in that file.
6. bash scripts/run_robot_server.sh start

Wait for green SERVER READY; failures show the check reason and container logs.
Inspect: bash scripts/run_robot_server.sh logs
Stop:    bash scripts/run_robot_server.sh stop

This bundle contains prebuilt images, not sources for rebuilding them.
Use the full repository for `run_robot_server.sh build`.
See docs/DEPLOY_RASPBERRY_PI5.md for deployment steps.
See docs/RUN_ROBOT_AND_LAPTOP.md for robot and laptop commands.
The laptop needs its own workspace, AI dependencies and local model files.
Old amd64 NUC bundles cannot run natively on the Pi.
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New .tar.gz file; never overwrite')
    args = parser.parse_args()
    for image in IMAGES:
        try:
            architecture = subprocess.check_output(
                ['docker', 'image', 'inspect', '--format', '{{.Architecture}}', image],
                text=True).strip()
        except subprocess.CalledProcessError:
            parser.error(f'Missing {image}; run run_robot_server.sh build on the Pi first.')
        if architecture != 'arm64':
            parser.error(f'{image} must be arm64 for Pi 5, got {architecture}')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation protects an earlier deployment bundle from replacement.
    with args.output.open('xb') as output:
        with tempfile.TemporaryDirectory(prefix='robot-pi5-package-') as temporary:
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
