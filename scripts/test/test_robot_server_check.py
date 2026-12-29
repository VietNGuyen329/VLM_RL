"""Read-only robot readiness tests; synthetic data never sends motor commands."""

import importlib.util
import io
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest


ROOT = Path(__file__).resolve().parents[2]


def load(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / f'scripts/{name}.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


probe = load('robot_server_probe')
check = load('robot_server_check')


class RobotReadinessValidationTest(unittest.TestCase):
    def test_repeated_stamps_stale_and_invalid_samples_cannot_pass(self):
        sample = probe.Sample(0.5)
        now = time.time_ns()
        for _ in range(4):
            sample.update(now, now, lambda: None)
        self.assertFalse(sample.status(now)[0])
        for offset in (1, 2):
            sample.update(now + offset, now + offset, lambda: None)
        self.assertTrue(sample.status(now + 2)[0])
        self.assertFalse(sample.status(now + 600_000_000)[0])
        sample.update(now + 3, now + 3, lambda: (_ for _ in ()).throw(ValueError('NaN')))
        self.assertFalse(sample.status(now + 3)[0])
        self.assertIn('NaN', sample.error)

    def test_bad_imu_and_all_nan_lidar_fail_open_space_passes(self):
        vector = NS(x=0., y=0., z=0.)
        imu = NS(header=NS(frame_id='imu'), angular_velocity=vector,
                 linear_acceleration=vector, angular_velocity_covariance=[-1.] + [0.] * 8,
                 linear_acceleration_covariance=[0.] * 9)
        with self.assertRaises(ValueError):
            probe.validate_ros('imu', imu)
        scan = NS(header=NS(frame_id='laser'), angle_min=-1., angle_max=1.,
                  angle_increment=1., range_min=0.1, range_max=10., ranges=[float('nan')])
        with self.assertRaises(ValueError):
            probe.validate_ros('scan', scan)
        scan.ranges = [float('inf')] * 3
        probe.validate_ros('scan', scan)

    def test_bad_encoded_depth_and_uncalibrated_camera_fail(self):
        import cv2
        import numpy as np

        header = dict(version=1, encoding='16UC1; png', width=2, height=2, frame_id='camera')
        for image in (np.zeros((2, 2), dtype=np.uint16), np.ones((2, 2), dtype=np.uint8)):
            encoded = cv2.imencode('.png', image)[1].tobytes()
            with self.assertRaises(ValueError):
                probe.validate_packet(header, encoded, True)
        encoded = cv2.imencode('.png', np.full((2, 2), 1000, dtype=np.uint16))[1].tobytes()
        probe.validate_packet(header, encoded, True)
        with self.assertRaises(ValueError):
            probe.validate_packet(header, b'not a PNG', True)
        info = dict(width=2, height=2, k=[0.] * 9, header=dict(frame_id='camera'))
        with self.assertRaisesRegex(ValueError, 'fx/fy'):
            probe.validate_calibration(info, header)

    def test_terminal_ok_and_fail_have_requested_colors(self):
        stream = io.StringIO()
        stream.isatty = lambda: True
        reporter = check.Reporter(stream)
        reporter.line('OK', 'camera')
        reporter.line('FAIL', 'serial disconnected')
        reporter.line('SERVER READY', 'ready')
        self.assertIn('\033[32m[OK]', stream.getvalue())
        self.assertIn('\033[31m[FAIL]', stream.getvalue())
        self.assertIn('\033[32m[SERVER READY]', stream.getvalue())


FIXTURE = '''
import json
import os
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as qos
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import zmq

root = Path(os.environ['ROBOT_FIXTURE_ROOT'])
rclpy.init()
node = Node('robot_readiness_fixture_mcu')
topics = {'/odom/unfiltered': Odometry, '/odom': Odometry, '/imu/data': Imu, '/scan': LaserScan}
pubs = {topic: node.create_publisher(kind, topic, qos) for topic, kind in topics.items()}
subscription = node.create_subscription(
    Twist, '/cmd_vel', lambda msg: (root / 'command_seen').touch(), 10)
static = StaticTransformBroadcaster(node)
dynamic = TransformBroadcaster(node)
transforms = []
for frame in ('camera_color_optical_frame', 'imu_link', 'laser'):
    transform = TransformStamped()
    transform.header.frame_id = 'base_link'
    transform.child_frame_id = frame
    transform.transform.rotation.w = 1.0
    transforms.append(transform)
static.sendTransform(transforms)
context = zmq.Context()
publisher = context.socket(zmq.PUB)
publisher.setsockopt(zmq.LINGER, 0)
publisher.bind('tcp://127.0.0.1:' + os.environ['ZMQ_CAMERA_PORT'])
rgb = cv2.imencode('.jpg', np.zeros((2, 2, 3), dtype=np.uint8))[1].tobytes()
depth = cv2.imencode('.png', np.full((2, 2), 1000, dtype=np.uint16))[1].tobytes()
zero_depth = cv2.imencode('.png', np.zeros((2, 2), dtype=np.uint16))[1].tobytes()

def send(topic, header, payload=b''):
    publisher.send_multipart([topic.encode(), json.dumps(header).encode(), payload])

def publish():
    stamp = node.get_clock().now().to_msg()
    if not (root / 'pause_base').exists():
        for topic, kind in topics.items():
            message = kind()
            message.header.stamp = stamp
            if kind is Odometry:
                message.header.frame_id = 'odom'
                message.child_frame_id = 'base_link'
                message.pose.pose.orientation.w = 1.0
            elif kind is Imu:
                message.header.frame_id = 'imu_link'
                message.linear_acceleration.z = 9.8
            else:
                message.header.frame_id = 'laser'
                message.angle_min = -1.0
                message.angle_max = 1.0
                message.angle_increment = 1.0
                message.range_min = 0.1
                message.range_max = 10.0
                message.ranges = [2.0] * 3
            pubs[topic].publish(message)
        transform = TransformStamped()
        transform.header.frame_id = 'odom'
        transform.header.stamp = stamp
        transform.child_frame_id = 'base_link'
        transform.transform.rotation.w = 1.0
        dynamic.sendTransform(transform)
    send('camera.status.v1', dict(version=1, capture_time_ns=time.time_ns(), sent_messages=999))
    if (root / 'pause_camera').exists():
        return
    for stream, kind, encoding, data in (
            ('color', 'rgb', 'bgr8; jpeg', rgb),
            ('depth', 'depth', '16UC1; png',
             zero_depth if (root / 'zero_depth').exists() else depth)):
        info = dict(width=2, height=2, header=dict(frame_id='camera_color_optical_frame'),
                    k=[100., 0., 1., 0., 100., 1., 0., 0., 1.])
        if (root / 'bad_calibration').exists():
            info['k'][0] = 0.
        send('camera.info.v1', dict(version=1, stream=stream, camera_info=info))
        send('camera.' + kind + '.v1', dict(
            version=1, capture_time_ns=stamp.sec * 1000000000 + stamp.nanosec,
            frame_id='camera_color_optical_frame', width=2, height=2, encoding=encoding), data)

node.create_timer(0.05, publish)
(root / 'fixture_started').touch()
try:
    rclpy.spin(node)
finally:
    node.destroy_node()
    rclpy.shutdown()
    publisher.close()
    context.term()
'''


class RobotReadinessLiveTest(unittest.TestCase):
    def test_real_ros_zmq_loss_recovery_and_cleanup(self):
        try:
            import rclpy
            import cv2
            import zmq
        except ImportError:
            self.skipTest('Source ROS Humble with OpenCV and ZeroMQ to run live probes')
        with tempfile.TemporaryDirectory(prefix='robot-readiness-live-') as directory:
            root = Path(directory)
            fixture = root / 'fixture.py'
            fixture.write_text(FIXTURE)
            with socket.socket() as port_socket:
                port_socket.bind(('127.0.0.1', 0))
                port = str(port_socket.getsockname()[1])
            env = dict(os.environ, ROS_DOMAIN_ID=str(200 + os.getpid() % 10),
                       ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                       FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'docker/.fastrtps.xml'),
                       ROBOT_FIXTURE_ROOT=str(root), ZMQ_CAMERA_PORT=port,
                       CAMERA_MODE='realsense', LINOROBOT2_LASER_SENSOR='ld19', ODOM_TOPIC='/odom')
            processes, outputs, snapshots = [], {}, {}
            with (root / 'fixture.log').open('w') as log:
                sensors = subprocess.Popen([sys.executable, str(fixture)], env=env,
                                           stdout=log, stderr=subprocess.STDOUT)
                processes.append(sensors)
                try:
                    for mode in ('base', 'camera'):
                        process = subprocess.Popen(
                            [sys.executable, '-u', str(ROOT / 'scripts/robot_server_probe.py'), mode, '35'],
                            env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT)
                        processes.append(process)
                        outputs[process.stdout.fileno()] = process

                    buffers, transcript = {}, []

                    def wait_for(predicate, timeout=10):
                        deadline = time.monotonic() + timeout
                        while time.monotonic() < deadline:
                            readable, _, _ = select.select(list(outputs), [], [], 0.1)
                            for descriptor in readable:
                                chunk = os.read(descriptor, 65536)
                                if not chunk:
                                    self.fail(f'Probe exited: {transcript}; {log.name}')
                                buffers[descriptor] = buffers.get(descriptor, b'') + chunk
                                while b'\n' in buffers[descriptor]:
                                    line, buffers[descriptor] = buffers[descriptor].split(b'\n', 1)
                                    text = line.decode(errors='replace')
                                    transcript.append(text)
                                    if text.startswith(probe.PREFIX):
                                        snapshots.update(json.loads(text[len(probe.PREFIX):]))
                            if predicate():
                                return
                        self.fail(f'Timeout: {transcript[-12:]}; fixture={Path(log.name).read_text()}')

                    def ready():
                        return all(s in snapshots and all(v[0] for v in snapshots[s].values())
                                   for s in check.SERVICES)

                    wait_for(ready)
                    (root / 'pause_camera').touch()
                    wait_for(lambda: not snapshots['robot_camera']['RGB / ZeroMQ'][0])
                    self.assertFalse(snapshots['robot_camera']['ZeroMQ sender'][0])
                    (root / 'pause_camera').unlink()
                    wait_for(ready)
                    (root / 'zero_depth').touch()
                    wait_for(lambda: not snapshots['robot_camera']['Depth / ZeroMQ'][0])
                    self.assertIn('khoang cach hop le', snapshots['robot_camera']['Depth / ZeroMQ'][1])
                    (root / 'zero_depth').unlink()
                    wait_for(ready)
                    (root / 'bad_calibration').touch()
                    wait_for(lambda: not snapshots['robot_camera']['RGB-D / calibration'][0])
                    (root / 'bad_calibration').unlink()
                    wait_for(ready)
                    (root / 'pause_base').touch()
                    wait_for(lambda: not snapshots['micro_ros_agent']['/odom/unfiltered'][0] and
                             not snapshots['robot_base']['TF odom'][0])
                    (root / 'pause_base').unlink()
                    wait_for(ready)
                    self.assertFalse((root / 'command_seen').exists())
                    for process in processes[1:]:
                        process.stdin.close()
                        self.assertEqual(process.wait(timeout=4), 0)
                finally:
                    for process in reversed(processes):
                        if process.poll() is None:
                            process.send_signal(signal.SIGINT)
                            try:
                                process.wait(timeout=4)
                            except subprocess.TimeoutExpired:
                                process.kill()
                                process.wait(timeout=2)
                        if process.stdin and not process.stdin.closed:
                            process.stdin.close()
                        if process.stdout:
                            process.stdout.close()


if __name__ == '__main__':
    unittest.main()
