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
''')
        docker.chmod(0o755)
        self.trace = self.root / 'trace'
        self.trace.touch()

    def run_script(self, command, **overrides):
        env = dict(os.environ, PATH=f'{self.root}:{os.environ["PATH"]}',
                   PI5_TEST_TRACE=str(self.trace), **overrides)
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
