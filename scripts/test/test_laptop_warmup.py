"""Readiness validation without real sensors, model downloads or motor commands."""

import importlib.util
import io
import json
import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest import mock


ROOT = Path(__file__).resolve().parents[2]
SPEC = importlib.util.spec_from_file_location('laptop_warmup', ROOT / 'scripts/laptop_warmup.py')
warmup = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(warmup)


def header(seconds=10, frame='camera'):
    return NS(frame_id=frame, stamp=NS(sec=seconds, nanosec=0))


def image(kind='rgb', seconds=10):
    return NS(header=header(seconds), width=2, height=2,
              encoding='bgr8' if kind == 'rgb' else '16UC1',
              step=6 if kind == 'rgb' else 4, is_bigendian=False,
              data=bytes(12) if kind == 'rgb' else struct.pack('<4H', 1000, 0, 0, 2000))


def camera_info():
    return NS(header=header(), width=2, height=2, k=[100., 0., 1., 0., 100., 1., 0., 0., 1.])


class WarmupValidationTest(unittest.TestCase):
    def test_non_rl_modes_never_read_an_unrelated_checkpoint(self):
        with mock.patch.object(warmup, 'load_rl_config') as load:
            for profile in ('receive', 'perception', 'vlmdwa'):
                self.assertEqual(warmup.deployment_env(profile, '/missing/model.zip'), {})
            load.assert_not_called()

    def test_rl_modes_keep_the_selected_checkpoint_configuration(self):
        saved = {'env': {'scan_topic': '/selected/scan', 'odom_timeout': 0.3}}
        with mock.patch.object(warmup, 'load_rl_config', return_value=saved) as load:
            for profile in ('rl', 'vlmrl'):
                self.assertEqual(warmup.deployment_env(profile, '/selected/model.zip'), saved['env'])
            self.assertEqual(load.call_count, 2)
            load.assert_called_with('/selected/model.zip')

    def test_requires_advancing_source_samples(self):
        sample = warmup.LiveSample('rgb')
        for _ in range(3):
            sample.update(image(), 10_000_000_000, 10.)
        self.assertFalse(sample.status(10_000_000_000, 10.)[0])
        for seconds in (11, 12):
            sample.update(image(seconds=seconds), seconds * 1_000_000_000, float(seconds))
        self.assertTrue(sample.status(12_000_000_000, 12.)[0])
        self.assertFalse(sample.status(14_000_000_000, 14.)[0])

    def test_bad_or_future_stamps_and_clock_reset_revoke_readiness(self):
        sample = warmup.LiveSample('rgb')
        for seconds in (10, 11, 12):
            sample.update(image(seconds=seconds), seconds * 1_000_000_000, float(seconds))
        self.assertTrue(sample.status(12_000_000_000, 12.)[0])
        sample.update(image(seconds=20), 12_000_000_000, 12.)
        self.assertFalse(sample.status(12_000_000_000, 12.)[0])
        sample.update(image(seconds=9), 9_000_000_000, 13.)
        self.assertFalse(sample.status(9_000_000_000, 13.)[0])

    def test_rgbd_pair_geometry_calibration_and_sync(self):
        rgb, depth, color, depth_info = image(), image('depth'), camera_info(), camera_info()
        warmup.validate_rgbd(rgb, depth, color, depth_info)
        depth.width = 1
        with self.assertRaisesRegex(ValueError, 'dimensions'):
            warmup.validate_rgbd(rgb, depth, color, depth_info)
        depth.width = 2
        depth.header.stamp.nanosec = 160_000_000
        with self.assertRaisesRegex(ValueError, 'timestamps'):
            warmup.validate_rgbd(rgb, depth, color, depth_info)
        depth.header.stamp.nanosec = 0
        color.header.frame_id = 'wrong_camera'
        with self.assertRaisesRegex(ValueError, 'frame'):
            warmup.validate_rgbd(rgb, depth, color, depth_info)

    def test_invalid_image_and_uncalibrated_camera_fail(self):
        rgb = image()
        rgb.data = bytes(3)
        with self.assertRaises(ValueError):
            warmup.validate_message('rgb', rgb)
        info = camera_info()
        info.k[0] = 0
        with self.assertRaises(ValueError):
            warmup.validate_message('info', info)

    def test_depth_requires_real_measurements_and_accepts_big_endian(self):
        depth = image('depth')
        depth.data = bytes(8)
        with self.assertRaisesRegex(ValueError, 'no valid'):
            warmup.validate_message('depth', depth)
        depth.is_bigendian = True
        depth.data = struct.pack('>4H', 1000, 0, 0, 2000)
        warmup.validate_message('depth', depth)

    def test_empty_people_scene_is_valid(self):
        message = NS(header=header(), people=[])
        warmup.validate_message('people', message)
        warmup.validate_message('observations', message)

    def test_invalid_tracking_coordinates_fail(self):
        person = NS(pose=NS(position=NS(x=float('nan'), y=0., z=0.)),
                    velocity=NS(linear=NS(x=0., y=0., z=0.)))
        with self.assertRaisesRegex(ValueError, 'nonfinite'):
            warmup.validate_message('people', NS(header=header(), people=[person]))

    def test_imu_nan_and_scan_all_nan_fail_but_open_space_is_valid(self):
        imu = NS(header=header(), angular_velocity=NS(x=0., y=0., z=float('nan')),
                 linear_acceleration=NS(x=0., y=0., z=9.8),
                 angular_velocity_covariance=[0.] * 9, linear_acceleration_covariance=[0.] * 9)
        with self.assertRaises(ValueError):
            warmup.validate_message('imu', imu)
        scan = NS(header=header(), angle_min=-1., angle_max=1., angle_increment=1.,
                  range_min=0.1, range_max=10., ranges=[float('nan')] * 3)
        with self.assertRaises(ValueError):
            warmup.validate_message('scan', scan)
        scan.ranges = [float('inf')] * 3
        warmup.validate_message('scan', scan)

    def test_bad_odometry_quaternion_and_nan_fail(self):
        point = lambda: NS(x=0., y=0., z=0.)
        message = NS(header=header(), child_frame_id='base_link',
                     pose=NS(pose=NS(position=point(), orientation=NS(x=0., y=0., z=0., w=1.)),
                             covariance=[0.] * 36),
                     twist=NS(twist=NS(linear=point(), angular=point()), covariance=[0.] * 36))
        warmup.validate_message('odom', message)
        message.pose.pose.orientation.w = 0.
        with self.assertRaisesRegex(ValueError, 'quaternion'):
            warmup.validate_message('odom', message)
        message.pose.pose.orientation.w = 1.
        message.twist.twist.linear.x = float('nan')
        with self.assertRaisesRegex(ValueError, 'nonfinite'):
            warmup.validate_message('odom', message)

    def test_local_models_and_missing_vlm_shard(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with self.assertRaises(ValueError):
                warmup.validate_yolo(root)
            (root / 'model.xml').write_text('<model/>')
            with self.assertRaises(ValueError):
                warmup.validate_yolo(root)
            (root / 'model.bin').write_bytes(b'weights')
            warmup.validate_yolo(root)
            for filename in ('config.json', 'tokenizer_config.json', 'tokenizer.json'):
                (root / filename).write_text('{}')
            (root / 'model-1.safetensors').write_bytes(b'weights')
            (root / 'model.safetensors.index.json').write_text(json.dumps({
                'weight_map': {'layer': 'model-2.safetensors'}}))
            with self.assertRaisesRegex(ValueError, 'shard'):
                warmup.validate_vlm(root)
            (root / 'model-2.safetensors').write_bytes(b'weights')
            warmup.validate_vlm(root)

    def test_rl_freshness_rejects_0_8s_lag_on_scan_and_odom(self):
        self.assertEqual(warmup.topic_max_age('scan'), 0.5)
        self.assertEqual(warmup.topic_max_age('odom'), 0.5)
        self.assertEqual(warmup.topic_max_age('imu'), 0.5)
        self.assertEqual(warmup.topic_max_age('people'), 1.0)
        self.assertEqual(warmup.topic_max_age('rgb'), 1.0)
        self.assertEqual(
            warmup.topic_max_age('scan', {'scan_timeout': 0.35}), 0.35)

        point = lambda: NS(x=0., y=0., z=0.)

        def make_odom(sec, nsec):
            return NS(
                header=NS(frame_id='odom', stamp=NS(sec=sec, nanosec=nsec)),
                child_frame_id='base_link',
                pose=NS(pose=NS(position=point(), orientation=NS(x=0., y=0., z=0., w=1.)),
                        covariance=[0.] * 36),
                twist=NS(twist=NS(linear=point(), angular=point()), covariance=[0.] * 36))

        def make_scan(sec, nsec):
            return NS(
                header=NS(frame_id='laser', stamp=NS(sec=sec, nanosec=nsec)),
                angle_min=-1., angle_max=1., angle_increment=1.,
                range_min=0.1, range_max=10., ranges=[2.0, 2.0, 2.0])

        # 0.8 s lag must fail the 0.5 s RL freshness limit (previously passed 1.0 s).
        for kind, factory in (('odom', make_odom), ('scan', make_scan)):
            sample = warmup.LiveSample(kind, max_age=warmup.topic_max_age(kind))
            for i in range(3):
                now_ns = 10_000_000_000 + i * 100_000_000
                stale_ns = now_ns - 800_000_000
                sec, nsec = divmod(stale_ns, 1_000_000_000)
                sample.update(factory(sec, nsec), now_ns, 10.0 + i * 0.1)
            ok, detail = sample.status(10_200_000_000, 10.2)
            self.assertFalse(ok)
            self.assertIn('0.50 s', detail)

            # 0.3 s lag is within 0.5 s and must pass once 3 advancing stamps arrive.
            for i in range(3):
                now_ns = 20_000_000_000 + i * 100_000_000
                fresh_ns = now_ns - 300_000_000
                sec, nsec = divmod(fresh_ns, 1_000_000_000)
                sample.update(factory(sec, nsec), now_ns, 20.0 + i * 0.1)
            ok, _ = sample.status(20_200_000_000, 20.2)
            self.assertTrue(ok)

    def test_success_is_green_in_terminal(self):
        class Terminal(io.StringIO):
            def isatty(self):
                return True
        stream = Terminal()
        warmup.Reporter(stream).line('SUCCESS', 'Press Enter')
        self.assertIn('\033[32m[SUCCESS]', stream.getvalue())


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'source ROS Humble to run live fixture')
class WarmupRosTest(unittest.TestCase):
    """Publish synthetic inputs on an isolated domain, never /cmd_vel."""

    def test_lost_stream_revokes_stability_hold_until_data_returns(self):
        with tempfile.TemporaryDirectory(prefix='warmup-ros-test-') as directory:
            root = Path(directory)
            fixture = root / 'sensors.py'
            fixture.write_text('''
import os
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image, CameraInfo, Imu, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from social_perception.msg import People, PeopleObservations, VlmPersonStates
from tf2_ros import StaticTransformBroadcaster

rclpy.init()
node = Node('fixture_mcu')
root = Path(os.environ['FIXTURE_ROOT'])
specs = {
    '/odom/unfiltered': Odometry, '/odom': Odometry, '/imu/data': Imu,
    '/scan': LaserScan, '/camera/color/image_raw': Image,
    '/camera/aligned_depth_to_color/image_raw': Image,
    '/camera/color/camera_info': CameraInfo,
    '/camera/aligned_depth_to_color/camera_info': CameraInfo,
    '/people/tracks': People, '/people_observations': PeopleObservations,
    '/social_perception/vlm_person_states': VlmPersonStates,
}
pubs = {topic: node.create_publisher(kind, topic, qos) for topic, kind in specs.items()}
subscription = node.create_subscription(
    Twist, '/cmd_vel', lambda msg: (root / 'command_seen').touch(), 10)
broadcaster = StaticTransformBroadcaster(node)
transforms = []
for parent, child in [('odom', 'base_link'), ('base_link', 'camera_color_optical_frame'),
                      ('base_link', 'laser'), ('base_link', 'imu_link')]:
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.rotation.w = 1.0
    transforms.append(transform)
broadcaster.sendTransform(transforms)

def publish():
    if (root / 'paused').exists():
        return
    stamp = node.get_clock().now().to_msg()
    for topic, kind in specs.items():
        if kind is VlmPersonStates:
            continue  # Empty scenes must not require fabricated VLM results.
        message = kind()
        message.header.stamp = stamp
        message.header.frame_id = 'camera_color_optical_frame'
        if kind is Odometry:
            message.header.frame_id = 'odom'
            message.child_frame_id = 'base_link'
            message.pose.pose.orientation.w = 1.0
        elif kind is Imu:
            message.header.frame_id = 'imu_link'
            message.linear_acceleration.z = 9.8
        elif kind is LaserScan:
            message.header.frame_id = 'laser'
            message.angle_min = -1.0
            message.angle_max = 1.0
            message.angle_increment = 1.0
            message.range_min = 0.1
            message.range_max = 10.0
            message.ranges = [2.0, 2.0, 2.0]
        elif kind is Image:
            message.width = message.height = 2
            depth = 'depth' in topic
            message.encoding = '16UC1' if depth else 'bgr8'
            message.step = 4 if depth else 6
            message.data = bytes([232, 3] * 4) if depth else bytes(12)
        elif kind is CameraInfo:
            message.width = message.height = 2
            message.k = [100., 0., 1., 0., 100., 1., 0., 0., 1.]
        elif kind in (People, PeopleObservations):
            message.header.frame_id = 'odom'
        pubs[topic].publish(message)

timer = node.create_timer(0.05, publish)
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.shutdown()
''')
            env = dict(os.environ, ROS_DOMAIN_ID=str(170 + os.getpid() % 10),
                       ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                       FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'docker/.fastrtps.xml'),
                       FIXTURE_ROOT=str(root))
            with (root / 'fixture.log').open('w') as fixture_log:
                sensors = subprocess.Popen([sys.executable, str(fixture)], env=env,
                                           stdout=fixture_log, stderr=subprocess.STDOUT)
                master, slave = pty.openpty()
                probe = subprocess.Popen([
                    sys.executable, str(ROOT / 'scripts/laptop_warmup.py'), 'live',
                    '--profile', 'vlmrl', '--with-perception', '--with-vlm',
                    '--confirm', '--timeout', '12'], env=env,
                    stdin=slave, stdout=slave, stderr=slave)
                os.close(slave)
                output = ''

                def wait_for(text, count=1):
                    nonlocal output
                    deadline = time.monotonic() + 16
                    while time.monotonic() < deadline:
                        if output.count(text) >= count:
                            return
                        if select.select([master], [], [], 0.1)[0]:
                            try:
                                output += os.read(master, 65536).decode(errors='replace')
                            except OSError:
                                break
                    self.fail(
                        f'Missing {text!r}: {output}; '
                        f'fixture={(root / "fixture.log").read_text()}')

                try:
                    wait_for('Confirming stability for 2.0 s')
                    self.assertIsNone(probe.poll())
                    (root / 'paused').touch()
                    wait_for('Readiness lost during 2.0 s final check')
                    self.assertIsNone(probe.poll())
                    (root / 'paused').unlink()
                    wait_for('[SUCCESS]')
                    self.assertIn('\033[32m[SUCCESS]', output)
                    self.assertEqual(probe.wait(timeout=5), 0)
                    self.assertFalse((root / 'command_seen').exists())
                finally:
                    for process in (probe, sensors):
                        if process.poll() is None:
                            process.send_signal(signal.SIGINT)
                            try:
                                process.wait(timeout=5)
                            except subprocess.TimeoutExpired:
                                process.kill()
                                process.wait(timeout=3)
                    os.close(master)

    def test_flapping_stream_hits_hard_timeout_without_hanging(self):
        with tempfile.TemporaryDirectory(prefix='warmup-flap-test-') as directory:
            root = Path(directory)
            fixture = root / 'flapping_sensors.py'
            fixture.write_text('''
import os
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image, CameraInfo, Imu, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from social_perception.msg import People, PeopleObservations, VlmPersonStates
from tf2_ros import StaticTransformBroadcaster

rclpy.init()
node = Node('fixture_mcu')
specs = {
    '/odom/unfiltered': Odometry, '/odom': Odometry, '/imu/data': Imu,
    '/scan': LaserScan, '/camera/color/image_raw': Image,
    '/camera/aligned_depth_to_color/image_raw': Image,
    '/camera/color/camera_info': CameraInfo,
    '/camera/aligned_depth_to_color/camera_info': CameraInfo,
    '/people/tracks': People, '/people_observations': PeopleObservations,
    '/social_perception/vlm_person_states': VlmPersonStates,
}
pubs = {topic: node.create_publisher(kind, topic, qos) for topic, kind in specs.items()}
node.create_subscription(Twist, '/cmd_vel', lambda msg: None, 10)
broadcaster = StaticTransformBroadcaster(node)
transforms = []
for parent, child in [('odom', 'base_link'), ('base_link', 'camera_color_optical_frame'),
                      ('base_link', 'laser'), ('base_link', 'imu_link')]:
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.rotation.w = 1.0
    transforms.append(transform)
broadcaster.sendTransform(transforms)
start = time.monotonic()

def publish():
    # Flap: healthy for 0.8 s, then drop for 0.7 s repeatedly (never stable for 2.0 s).
    phase = (time.monotonic() - start) % 1.5
    if phase > 0.8:
        return
    stamp = node.get_clock().now().to_msg()
    for topic, kind in specs.items():
        if kind is VlmPersonStates:
            continue
        message = kind()
        message.header.stamp = stamp
        message.header.frame_id = 'camera_color_optical_frame'
        if kind is Odometry:
            message.header.frame_id = 'odom'
            message.child_frame_id = 'base_link'
            message.pose.pose.orientation.w = 1.0
        elif kind is Imu:
            message.header.frame_id = 'imu_link'
            message.linear_acceleration.z = 9.8
        elif kind is LaserScan:
            message.header.frame_id = 'laser'
            message.angle_min = -1.0
            message.angle_max = 1.0
            message.angle_increment = 1.0
            message.range_min = 0.1
            message.range_max = 10.0
            message.ranges = [2.0, 2.0, 2.0]
        elif kind is Image:
            message.width = message.height = 2
            depth = 'depth' in topic
            message.encoding = '16UC1' if depth else 'bgr8'
            message.step = 4 if depth else 6
            message.data = bytes([232, 3] * 4) if depth else bytes(12)
        elif kind is CameraInfo:
            message.width = message.height = 2
            message.k = [100., 0., 1., 0., 100., 1., 0., 0., 1.]
        elif kind in (People, PeopleObservations):
            message.header.frame_id = 'odom'
        pubs[topic].publish(message)

node.create_timer(0.05, publish)
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.shutdown()
''')
            env = dict(os.environ, ROS_DOMAIN_ID=str(180 + os.getpid() % 10),
                       ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                       FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'docker/.fastrtps.xml'))
            sensors = subprocess.Popen([sys.executable, str(fixture)], env=env,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                started = time.monotonic()
                result = subprocess.run([
                    sys.executable, str(ROOT / 'scripts/laptop_warmup.py'), 'live',
                    '--profile', 'vlmrl', '--with-perception', '--with-vlm',
                    '--confirm', '--timeout', '2.5'],
                    env=env, capture_output=True, text=True, timeout=6.0)
                elapsed = time.monotonic() - started
                self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertLess(elapsed, 4.5)
                self.assertIn('[FAIL]', result.stdout)
            finally:
                sensors.send_signal(signal.SIGINT)
                try:
                    sensors.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    sensors.kill()
                    sensors.wait(timeout=3)

    def test_stale_0_8s_odom_and_scan_fail_live_warmup(self):
        with tempfile.TemporaryDirectory(prefix='warmup-stale-test-') as directory:
            root = Path(directory)
            fixture = root / 'stale_sensors.py'
            fixture.write_text('''
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from sensor_msgs.msg import Image, CameraInfo, Imu, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Twist
from social_perception.msg import People, PeopleObservations, VlmPersonStates
from tf2_ros import StaticTransformBroadcaster

rclpy.init()
node = Node('fixture_mcu')
specs = {
    '/odom/unfiltered': Odometry, '/odom': Odometry, '/imu/data': Imu,
    '/scan': LaserScan, '/camera/color/image_raw': Image,
    '/camera/aligned_depth_to_color/image_raw': Image,
    '/camera/color/camera_info': CameraInfo,
    '/camera/aligned_depth_to_color/camera_info': CameraInfo,
    '/people/tracks': People, '/people_observations': PeopleObservations,
    '/social_perception/vlm_person_states': VlmPersonStates,
}
pubs = {topic: node.create_publisher(kind, topic, qos) for topic, kind in specs.items()}
node.create_subscription(Twist, '/cmd_vel', lambda msg: None, 10)
broadcaster = StaticTransformBroadcaster(node)
transforms = []
for parent, child in [('odom', 'base_link'), ('base_link', 'camera_color_optical_frame'),
                      ('base_link', 'laser'), ('base_link', 'imu_link')]:
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.rotation.w = 1.0
    transforms.append(transform)
broadcaster.sendTransform(transforms)

def publish():
    now_ns = node.get_clock().now().nanoseconds
    fresh_ns = now_ns
    stale_ns = now_ns - 800_000_000  # 0.8 s lag (> 0.5 s RL scan/odom timeout)
    for topic, kind in specs.items():
        if kind is VlmPersonStates:
            continue
        message = kind()
        stamp_ns = stale_ns if kind in (Odometry, LaserScan) else fresh_ns
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        message.header.frame_id = 'camera_color_optical_frame'
        if kind is Odometry:
            message.header.frame_id = 'odom'
            message.child_frame_id = 'base_link'
            message.pose.pose.orientation.w = 1.0
        elif kind is Imu:
            message.header.frame_id = 'imu_link'
            message.linear_acceleration.z = 9.8
        elif kind is LaserScan:
            message.header.frame_id = 'laser'
            message.angle_min = -1.0
            message.angle_max = 1.0
            message.angle_increment = 1.0
            message.range_min = 0.1
            message.range_max = 10.0
            message.ranges = [2.0, 2.0, 2.0]
        elif kind is Image:
            message.width = message.height = 2
            depth = 'depth' in topic
            message.encoding = '16UC1' if depth else 'bgr8'
            message.step = 4 if depth else 6
            message.data = bytes([232, 3] * 4) if depth else bytes(12)
        elif kind is CameraInfo:
            message.width = message.height = 2
            message.k = [100., 0., 1., 0., 100., 1., 0., 0., 1.]
        elif kind in (People, PeopleObservations):
            message.header.frame_id = 'odom'
        pubs[topic].publish(message)

node.create_timer(0.05, publish)
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.shutdown()
''')
            env = dict(os.environ, ROS_DOMAIN_ID=str(190 + os.getpid() % 10),
                       ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                       FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'docker/.fastrtps.xml'))
            sensors = subprocess.Popen([sys.executable, str(fixture)], env=env,
                                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                result = subprocess.run([
                    sys.executable, str(ROOT / 'scripts/laptop_warmup.py'), 'live',
                    '--profile', 'vlmrl', '--with-perception', '--with-vlm',
                    '--confirm', '--timeout', '1.8'],
                    env=env, capture_output=True, text=True, timeout=6.0)
                self.assertNotEqual(result.returncode, 0, result.stdout + result.stderr)
                self.assertNotIn('[SUCCESS]', result.stdout)
                self.assertIn('0.50 s', result.stdout)
            finally:
                sensors.send_signal(signal.SIGINT)
                try:
                    sensors.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    sensors.kill()
                    sensors.wait(timeout=3)


if __name__ == '__main__':
    unittest.main()
