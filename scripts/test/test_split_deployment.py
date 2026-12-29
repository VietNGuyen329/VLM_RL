"""Check deployment command boundaries without starting a real robot."""

from pathlib import Path
import os
import pty
import select
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[2]


class SplitDeploymentTest(unittest.TestCase):
    def laptop(self, *args):
        return subprocess.run(
            ['bash', str(ROOT / 'scripts/run_laptop_ai.sh'), *args],
            cwd='/tmp', capture_output=True, text=True, check=False)

    def test_receive_does_not_launch_ai_or_hardware(self):
        result = self.laptop('receive', '192.168.1.50', '--dry-run')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('tcp://192.168.1.50:5555', result.stdout)
        self.assertIn('ROS_LOCALHOST_ONLY=0', result.stdout)
        self.assertNotIn('perception:', result.stdout)
        self.assertNotIn('controller:', result.stdout)
        self.assertNotIn('bringup.launch.py', result.stdout)

    def test_real_depth_topics_match_receiver(self):
        result = self.laptop('perception', 'robot.local', '--dry-run')
        self.assertEqual(result.returncode, 0, result.stderr)
        config = yaml.safe_load((ROOT / 'social_perception/config/'
                                 'social_vlm_perception_real.yaml').read_text())
        params = config['social_vlm_perception']['ros__parameters']
        for output, input_name in (
                ('output_depth_topic', 'depth_topic'),
                ('output_depth_camera_info_topic', 'depth_camera_info_topic')):
            self.assertIn(f'{output}:={params[input_name]}', result.stdout)
        self.assertIn('social_vlm_perception_real.yaml', result.stdout)
        self.assertNotIn('controller:', result.stdout)

    def test_rl_and_dwa_are_mutually_exclusive(self):
        rl = self.laptop('vlmrl', 'robot.local', '--model-path',
                         '/tmp/my model.zip', '--port', '5566', '--dry-run')
        self.assertEqual(rl.returncode, 0, rl.stderr)
        self.assertIn('rl_agent.launch.py', rl.stdout)
        self.assertIn('my\\ model.zip', rl.stdout)
        self.assertIn('tcp://robot.local:5566', rl.stdout)
        self.assertNotIn('vlm_dwa_baseline.launch.py', rl.stdout)
        dwa = self.laptop('vlmdwa', 'robot.local', '--dry-run')
        self.assertEqual(dwa.returncode, 0, dwa.stderr)
        self.assertIn('vlm_dwa_baseline.launch.py', dwa.stdout)
        self.assertNotIn('rl_agent.launch.py', dwa.stdout)

    def test_invalid_arguments_fail_before_startup(self):
        for args in [(), ('invalid', 'robot'), ('receive',),
                     ('receive', 'robot;echo'),
                     ('receive', 'robot', '--port', '65536'),
                     ('receive', 'robot', '--port'),
                     ('receive', 'robot', '--unknown')]:
            with self.subTest(args=args):
                result = self.laptop(*args, '--dry-run')
                self.assertNotEqual(result.returncode, 0)

    def test_docker_camera_is_isolated_from_command_domain(self):
        config = yaml.safe_load((ROOT / 'docker/docker-compose.robot.yaml').read_text())
        services = config['services']
        for service in services.values():
            self.assertEqual(service['platform'], 'linux/arm64')
        for name in ('robot_base', 'robot_camera'):
            self.assertIn('vlm-social-nav-robot:pi5', services[name]['image'])
        self.assertIn('ROS_LOCALHOST_ONLY=1', services['robot_camera']['environment'])
        for name in ('robot_base', 'micro_ros_agent'):
            self.assertIn('ROS_LOCALHOST_ONLY=0', services[name]['environment'])
        self.assertEqual(services['robot_camera']['command'], ['camera'])
        self.assertEqual(services['robot_base']['command'], ['base'])


class WarmupGateTest(unittest.TestCase):
    """Exercise the real shell ordering with fake node processes, in a PTY."""

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='laptop-gate-test-')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        for name in ('scripts', 'install', 'bin'):
            (self.root / name).mkdir()
        setup = self.root / 'ros_setup.bash'
        setup.write_text('')
        (self.root / 'install/setup.bash').write_text('')
        source = (ROOT / 'scripts/run_laptop_ai.sh').read_text()
        # Keep production startup ordering; replace only external ROS setup.
        (self.root / 'scripts/run_laptop_ai.sh').write_text(
            source.replace('/opt/ros/humble/setup.bash', str(setup)))
        rl_source = (ROOT / 'scripts/run_rl_real.sh').read_text()
        (self.root / 'scripts/run_rl_real.sh').write_text(
            rl_source.replace('/opt/ros/humble/setup.bash', str(setup)))
        self.model = self.root / 'model.zip'
        self.model.touch()
        self.trace = self.root / 'trace'
        self.trace.write_text('')
        ros2 = self.root / 'bin/ros2'
        ros2.write_text(f'#!{sys.executable}\n' + '''
import os
from pathlib import Path
import signal
import sys
import time

root = Path(os.environ['TEST_ROOT'])
if sys.argv[1:3] == ['pkg', 'prefix']:
    print(root)
    sys.exit(0)
arguments = ' '.join(sys.argv)
name = ('receiver' if 'zmq_camera_receiver.py' in arguments else
        'perception' if 'social_vlm_perception.launch.py' in arguments else
        'vlm' if 'social_vlm_interaction.py' in arguments else 'controller')
with (root / 'trace').open('a') as stream:
    stream.write('start:' + name + '\\n')
if name == 'perception':
    print('SẴN SÀNG: camera + YOLO hoạt động', flush=True)
if name == 'vlm':
    print('VLM ready via Unsloth:', flush=True)
signal.signal(signal.SIGINT, lambda *args: sys.exit(0))
signal.signal(signal.SIGTERM, lambda *args: sys.exit(0))
while True:
    if name == 'vlm' and (root / 'fail_vlm').exists():
        print('Failed to initialize QwenLoraBackend: fixture failure', flush=True)
        sys.exit(1)
    time.sleep(0.05)
''')
        python = self.root / 'bin/python3'
        python.write_text('''#!/bin/bash
set -eu
echo "probe:$2" >> "$TEST_ROOT/trace"
echo "probe-args:$*" >> "$TEST_ROOT/trace"
if [[ " $* " == *" --confirm "* ]]; then
    printf '\\033[33m[WAIT] Confirming stability for 2.0 s before starting...\\033[0m\\n'
    while [[ -f "$TEST_ROOT/hold_warmup" ]]; do
        sleep 0.05
    done
    printf '\\033[32m[SUCCESS] Warm-up passed (stable for 2.0 s). Starting automatically...\\033[0m\\n'
    echo confirmed >> "$TEST_ROOT/trace"
fi
''')
        ros2.chmod(0o755)
        python.chmod(0o755)
        (self.root / 'hold_warmup').touch()
        self.master, slave = pty.openpty()
        env = dict(os.environ, TEST_ROOT=str(self.root), XDG_RUNTIME_DIR=str(self.root),
                   PATH=f'{self.root / "bin"}:{os.environ["PATH"]}', ROS_DOMAIN_ID='183')
        self.env = env
        self.process = subprocess.Popen([
            'bash', str(self.root / 'scripts/run_laptop_ai.sh'), 'vlmrl', 'robot.local',
            '--model-path', '/fixture/model.zip', '--yolo-model', '/fixture/yolo',
            '--vlm-model', '/fixture/vlm'],
            stdin=slave, stdout=slave, stderr=slave, env=env, start_new_session=True)
        os.close(slave)
        self.addCleanup(self.stop_process)
        self.output = ''

    def stop_process(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGTERM)
            try:
                self.process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGKILL)
                self.process.wait(timeout=3)
        os.close(self.master)

    def wait_for(self, predicate, timeout=12):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            if select.select([self.master], [], [], 0.1)[0]:
                try:
                    self.output += os.read(self.master, 65536).decode(errors='replace')
                except OSError:
                    break
        self.fail(f'Timed out; output={self.output!r}; trace={self.trace.read_text()!r}')

    def wait_for_trace(self, predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.05)
        self.fail(f'Timed out waiting for trace: {self.trace.read_text()!r}')

    def test_controller_starts_automatically_after_warmup(self):
        self.wait_for(lambda: 'Confirming stability' in self.output)
        self.assertNotIn('start:controller', self.trace.read_text())
        (self.root / 'hold_warmup').unlink()
        self.wait_for(lambda: 'start:controller' in self.trace.read_text())
        self.assertIn('[SUCCESS]', self.output)
        self.assertIn('confirmed', self.trace.read_text())

    def test_cancel_does_not_start_controller(self):
        self.wait_for(lambda: 'Confirming stability' in self.output)
        self.process.send_signal(signal.SIGINT)
        self.process.wait(timeout=12)
        self.assertNotIn('start:controller', self.trace.read_text())
        self.assertNotEqual(self.process.returncode, 0)

    def test_model_failure_while_waiting_blocks_controller(self):
        self.wait_for(lambda: 'Confirming stability' in self.output)
        (self.root / 'fail_vlm').touch()
        self.process.wait(timeout=12)
        self.assertNotIn('start:controller', self.trace.read_text())
        self.assertNotEqual(self.process.returncode, 0)

    def test_standalone_rl_is_blocked_by_full_pipeline_lock(self):
        self.wait_for(lambda: 'Confirming stability' in self.output)
        result = subprocess.run(
            ['bash', str(self.root / 'scripts/run_rl_real.sh'), str(self.model)],
            env=self.env, capture_output=True, text=True, timeout=3)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Another controller', result.stderr)
        self.assertNotIn('start:controller', self.trace.read_text())

    def test_concurrent_rl_is_blocked_during_warmup_and_after_exec(self):
        self.wait_for(lambda: 'Confirming stability' in self.output)
        self.process.send_signal(signal.SIGTERM)
        self.process.wait(timeout=12)
        self.trace.write_text('')
        command = ['bash', str(self.root / 'scripts/run_rl_real.sh'), str(self.model)]
        first = subprocess.Popen(command, env=self.env, stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
        try:
            self.wait_for_trace(lambda: 'probe:live' in self.trace.read_text())
            second = subprocess.run(command, env=self.env, capture_output=True,
                                    text=True, timeout=3)
            self.assertNotEqual(second.returncode, 0)
            self.assertIn('Another controller', second.stderr)
            self.assertNotIn('start:controller', self.trace.read_text())
            pipeline = subprocess.run([
                'bash', str(self.root / 'scripts/run_laptop_ai.sh'), 'vlmdwa', 'robot.local',
                '--vlm-model', '/fixture/vlm'], env=self.env,
                capture_output=True, text=True, timeout=3)
            self.assertNotEqual(pipeline.returncode, 0)
            self.assertIn('Another controller', pipeline.stderr)
            (self.root / 'hold_warmup').unlink()
            self.wait_for_trace(lambda: 'start:controller' in self.trace.read_text())
            third = subprocess.run(command, env=self.env, capture_output=True,
                                   text=True, timeout=3)
            self.assertNotEqual(third.returncode, 0)
            self.assertIn('Another controller', third.stderr)
        finally:
            if first.poll() is None:
                first.send_signal(signal.SIGTERM)
                first.wait(timeout=5)

    def test_non_rl_modes_do_not_forward_inherited_or_explicit_rl_path(self):
        self.wait_for(lambda: 'Confirming stability' in self.output)
        self.process.send_signal(signal.SIGTERM)
        self.process.wait(timeout=12)
        (self.root / 'hold_warmup').unlink()
        for profile in ('receive', 'perception', 'vlmdwa'):
            self.trace.write_text('')
            env = dict(self.env, MODEL_PATH='/missing/inherited/model.zip')
            process = subprocess.Popen([
                'bash', str(self.root / 'scripts/run_laptop_ai.sh'), profile, 'robot.local',
                '--yolo-model', '/fixture/yolo', '--vlm-model', '/fixture/vlm',
                '--model-path', '/missing/explicit/model.zip'], env=env,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                self.wait_for_trace(lambda: 'confirmed' in self.trace.read_text())
                self.assertIsNone(process.poll())
                trace = self.trace.read_text()
                self.assertNotIn('/missing/inherited', trace)
                self.assertNotIn('/missing/explicit', trace)
            finally:
                process.send_signal(signal.SIGTERM)
                process.wait(timeout=12)


if __name__ == '__main__':
    unittest.main()
