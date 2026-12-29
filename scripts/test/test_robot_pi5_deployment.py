"""Check ARM64 deployment guards without building images or starting hardware."""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import time
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location(
    'package_robot_server', ROOT / 'scripts/package_robot_server.py')
package = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(package)


class Pi5StartupTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='pi5-deploy-test-')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        docker = self.root / 'docker'
        docker.write_text(f'#!{sys.executable}\n' + '''
import json
import os
from pathlib import Path
import sys

args = sys.argv[1:]
with Path(os.environ['PI5_TEST_TRACE']).open('a') as stream:
    stream.write(json.dumps(args) + '\\n')
if args[:1] == ['info']:
    print(os.environ.get('PI5_TEST_HOST', 'aarch64'))
elif args[:2] == ['image', 'inspect']:
    if os.environ.get('PI5_TEST_MISSING'):
        sys.exit(1)
    print(os.environ.get('PI5_TEST_IMAGE_ARCH', 'arm64'))
elif args[:2] == ['buildx', 'inspect']:
    print('Platforms: ' + os.environ.get('PI5_TEST_PLATFORMS', 'linux/arm64'))
elif args[:1] == ['compose'] and '--images' in args:
    print('microros/micro-ros-agent:humble')
    print('vlm-social-nav-robot:pi5')
elif args[:1] == ['compose'] and 'ps' in args:
    print('micro_ros_agent robot_base robot_camera')
elif args[:1] == ['inspect']:
    entries = []
    for service in args[1:]:
        state = {'Status': 'running', 'ExitCode': 0, 'OOMKilled': False, 'Error': ''}
        if os.environ.get('PI5_TEST_STOPPED') == service:
            state.update(Status='exited', ExitCode=2, Error='serial device not found')
        restarts = int(os.environ.get('PI5_TEST_RESTART') == service and
                       (Path(os.environ['PI5_TEST_TRACE']).parent / 'probe_started').exists())
        entries.append({'Id': service, 'State': state, 'RestartCount': restarts,
                        'Config': {'Labels': {'com.docker.compose.service': service}}})
    print(json.dumps(entries))
elif args[:1] == ['compose'] and 'logs' in args:
    print('fixture: device disconnected / permission denied')
elif args[:1] == ['compose'] and 'exec' in args:
    import select
    import time
    service = args[args.index('-T') + 1]
    (Path(os.environ['PI5_TEST_TRACE']).parent / 'probe_started').touch()
    if os.environ.get('PI5_TEST_PROBE_CRASH') == service:
        print('fixture: missing ROS dependency', flush=True)
        sys.exit(1)
    started = time.monotonic()
    while not select.select([sys.stdin], [], [], 0.1)[0]:
        if os.environ.get('PI5_TEST_SILENT') == service and time.monotonic() - started > 0.4:
            continue
        groups = ('micro_ros_agent', 'robot_base') if service == 'robot_base' else ('robot_camera',)
        snapshots = {}
        for group in groups:
            ready = os.environ.get('PI5_TEST_NO_DATA') != group
            if os.environ.get('PI5_TEST_FLAP') == group:
                ready = (time.monotonic() - started) % 1.0 < 0.5
            snapshots[group] = {'fixture data': [ready, 'live' if ready else 'no camera frames']}
        print('ROBOT_CHECK ' + json.dumps(snapshots), flush=True)
''')
        docker.chmod(0o755)
        self.trace = self.root / 'trace'
        self.trace.touch()

    def run_script(self, command, **overrides):
        env = dict(os.environ, PATH=f'{self.root}:{os.environ["PATH"]}',
                   PI5_TEST_TRACE=str(self.trace), SERVER_STARTUP_TIMEOUT_SECONDS='8')
        env.update(overrides)
        result = subprocess.run(
            ['bash', str(ROOT / 'scripts/run_robot_server.sh'), command],
            env=env, capture_output=True, text=True, cwd='/tmp')
        calls = [json.loads(line) for line in self.trace.read_text().splitlines()]
        return result, calls

    def test_arm64_start_stays_offline(self):
        result, calls = self.run_script('start')
        self.assertEqual(result.returncode, 0, result.stderr)
        up = next(call for call in calls if call[0] == 'compose' and 'up' in call)
        self.assertEqual(up[-5:], ['up', '-d', '--no-build', '--pull', 'never'])
        self.assertFalse(any('build' in call or 'pull' in call for call in calls))
        self.assertIn('[SERVER READY]', result.stdout)
        self.assertEqual(sum('exec' in call for call in calls), 2)

    def test_running_without_data_fails_with_cause_and_logs(self):
        result, _ = self.run_script('start', PI5_TEST_NO_DATA='robot_camera',
                                    SERVER_STARTUP_TIMEOUT_SECONDS='1.2')
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('[SERVER READY]', result.stdout)
        self.assertIn('[FAIL] robot_camera | fixture data: no camera frames', result.stdout)
        self.assertIn('device disconnected / permission denied', result.stdout)

    def test_container_exit_and_restart_block_ready(self):
        for overrides in ({'PI5_TEST_STOPPED': 'micro_ros_agent'},
                          {'PI5_TEST_RESTART': 'robot_base'}):
            with self.subTest(overrides=overrides):
                marker = self.root / 'probe_started'
                marker.unlink(missing_ok=True)
                result, _ = self.run_script('start', **overrides)
                self.assertNotEqual(result.returncode, 0)
                self.assertNotIn('[SERVER READY]', result.stdout)
                self.assertIn('[FAIL]', result.stdout)
                self.assertIn('device disconnected', result.stdout)

    def test_probe_crash_is_reported_and_other_probe_stops(self):
        result, _ = self.run_script('start', PI5_TEST_PROBE_CRASH='robot_camera')
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('[SERVER READY]', result.stdout)
        self.assertIn('missing ROS dependency', result.stdout)

    def test_flapping_hits_deadline_and_never_reports_ready(self):
        started = time.monotonic()
        result, _ = self.run_script('start', PI5_TEST_FLAP='robot_camera',
                                    SERVER_STARTUP_TIMEOUT_SECONDS='2.8')
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('[SERVER READY]', result.stdout)
        self.assertLess(time.monotonic() - started, 7)

    def test_frozen_probe_snapshot_cannot_report_ready(self):
        result, _ = self.run_script('start', PI5_TEST_SILENT='robot_base',
                                    SERVER_STARTUP_TIMEOUT_SECONDS='2.5')
        self.assertNotEqual(result.returncode, 0)
        self.assertNotIn('[SERVER READY]', result.stdout)
        self.assertIn('khong co ket qua kiem tra moi', result.stdout)

    def test_invalid_timeout_does_not_start_containers(self):
        for value in ('0', '-1', 'nan', 'infinity'):
            result, calls = self.run_script('start', SERVER_STARTUP_TIMEOUT_SECONDS=value)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(any('up' in call for call in calls))

    def test_amd64_host_is_rejected_before_start(self):
        result, calls = self.run_script('start', PI5_TEST_HOST='x86_64')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('ARM64 Pi', result.stderr)
        self.assertFalse(any('up' in call for call in calls))

    def test_amd64_image_and_missing_image_are_rejected(self):
        for overrides in ({'PI5_TEST_IMAGE_ARCH': 'amd64'}, {'PI5_TEST_MISSING': '1'}):
            self.trace.write_text('')
            result, calls = self.run_script('start', **overrides)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(any('up' in call for call in calls))

    def test_build_requires_arm64_capable_builder(self):
        result, calls = self.run_script('build', PI5_TEST_PLATFORMS='linux/amd64')
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(any(call[0] == 'compose' for call in calls))

    def test_preparation_builds_and_pulls_only_selected_services(self):
        result, calls = self.run_script('build')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(calls[-2][-2:], ['build', 'robot_base'])
        self.assertEqual(calls[-1][-2:], ['pull', 'micro_ros_agent'])


class Pi5PackageTest(unittest.TestCase):
    def test_packaging_rejects_amd64_before_creating_output(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'robot-pi5-bundle.tar.gz'
            with (mock.patch.object(sys, 'argv', ['package_robot_server.py', str(output)]),
                  mock.patch.object(package.subprocess, 'check_output', return_value='amd64\n'),
                  mock.patch.object(package.subprocess, 'run') as save,
                  contextlib.redirect_stderr(io.StringIO())):
                with self.assertRaises(SystemExit) as error:
                    package.main()
                self.assertEqual(error.exception.code, 2)
                save.assert_not_called()
                self.assertFalse(output.exists())

    def test_arm64_bundle_contains_current_deployment_files(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'robot-pi5-bundle.tar.gz'

            def fake_save(command, check):
                self.assertTrue(check)
                self.assertEqual(command[-2:], list(package.IMAGES))
                Path(command[3]).write_bytes(b'fixture image archive')

            with (mock.patch.object(sys, 'argv', ['package_robot_server.py', str(output)]),
                  mock.patch.object(package.subprocess, 'check_output', return_value='arm64\n'),
                  mock.patch.object(package.subprocess, 'run', side_effect=fake_save),
                  contextlib.redirect_stdout(io.StringIO())):
                package.main()
            with tarfile.open(output) as archive:
                self.assertEqual(set(archive.getnames()),
                                 {'robot-images.tar', 'START_HERE.txt', *package.FILES})
                readme = archive.extractfile('START_HERE.txt').read().decode()
                self.assertIn('Raspberry Pi 5 8GB', readme)
                self.assertIn('ARM64', readme)
                self.assertIn('DEPLOY_RASPBERRY_PI5.md', readme)


if __name__ == '__main__':
    unittest.main()
