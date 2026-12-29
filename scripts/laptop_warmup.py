#!/usr/bin/env python3
"""Read-only laptop preflight: assets, live ROS data, TF and an Enter gate.

This helper never publishes goals, velocity commands or sensor messages.
ROS and AI imports are delayed so validation can be tested without a GPU.
"""

import argparse
from collections import deque
import importlib
import json
import math
from pathlib import Path
import select
import struct
import sys
import time
import zipfile


class Reporter:
    def __init__(self, stream=None):
        self.stream = sys.stdout if stream is None else stream
        self.previous = {}
        self.last_print = {}

    def show(self, label, ready, detail):
        status = 'OK' if ready else 'WAIT'
        value = status, detail
        if self.previous.get(label) != value:
            previous = self.previous.get(label)
            if (not ready and previous and previous[0] == 'WAIT' and
                    time.monotonic() - self.last_print.get(label, 0) < 5.0):
                return
            self.line(status, f'{label}: {detail}')
            self.previous[label] = value
            self.last_print[label] = time.monotonic()

    def line(self, status, message):
        colors = {'OK': '32', 'SUCCESS': '32', 'WAIT': '33', 'FAIL': '31'}
        line = f'[{status}] {message}'
        if self.stream.isatty() and status in colors:
            line = f'\033[{colors[status]}m{line}\033[0m'
        print(line, file=self.stream, flush=True)


def finite(values):
    return all(math.isfinite(float(value)) for value in values)


def xyz(value):
    return value.x, value.y, value.z


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def validate_message(kind, message):
    """Validate only fields used by this deployment, in ROS SI units."""
    if not message.header.frame_id.strip():
        raise ValueError('empty frame_id')
    if kind in ('rgb', 'depth'):
        encodings = ('rgb8', 'bgr8') if kind == 'rgb' else ('16UC1',)
        channels = 3 if kind == 'rgb' else 2
        if message.encoding not in encodings:
            raise ValueError(f'encoding {message.encoding!r}, expected {encodings}')
        if (message.width <= 0 or message.height <= 0 or
                message.step < message.width * channels or
                len(message.data) != message.step * message.height):
            raise ValueError('invalid dimensions/step/data length')
        if kind == 'depth':
            # Sample aligned depth across the image; 0/65535 are not distances.
            count = message.width * message.height
            positions = range(0, count, max(1, count // 1024))
            order = '>H' if message.is_bigendian else '<H'
            if not any(0 < struct.unpack_from(
                    order, message.data,
                    (index // message.width) * message.step +
                    (index % message.width) * 2)[0] < 65535 for index in positions):
                raise ValueError('no valid millimetre depth samples; check camera view')
    elif kind == 'info':
        if (message.width <= 0 or message.height <= 0 or
                len(message.k) != 9 or not finite(message.k) or
                message.k[0] <= 0 or message.k[4] <= 0):
            raise ValueError('invalid calibration/dimensions (fx/fy must be positive)')
    elif kind == 'odom':
        pose, twist = message.pose.pose, message.twist.twist
        quaternion = (*xyz(pose.orientation), pose.orientation.w)
        values = (*xyz(pose.position), *quaternion, *xyz(twist.linear),
                  *xyz(twist.angular), *message.pose.covariance,
                  *message.twist.covariance)
        if not finite(values) or not math.isclose(
                sum(value * value for value in quaternion), 1.0, abs_tol=0.05):
            raise ValueError('nonfinite odometry or invalid orientation quaternion')
        if not message.child_frame_id.strip():
            raise ValueError('empty child_frame_id')
    elif kind == 'imu':
        # EKF consumes angular velocity; unavailable orientation is permitted.
        values = (*xyz(message.angular_velocity), *xyz(message.linear_acceleration),
                  *message.angular_velocity_covariance,
                  *message.linear_acceleration_covariance)
        if not finite(values) or message.angular_velocity_covariance[0] == -1:
            raise ValueError('invalid/unavailable IMU angular velocity')
    elif kind == 'scan':
        if (not message.ranges or not finite((message.angle_min, message.angle_max,
                message.angle_increment, message.range_min, message.range_max)) or
                message.angle_increment <= 0 or
                message.range_max <= message.range_min or
                not any((math.isfinite(value) and
                         message.range_min <= value <= message.range_max) or
                        value == math.inf for value in message.ranges)):
            raise ValueError('invalid scan geometry/ranges (all-NaN is invalid)')
    elif kind == 'people':
        # Empty detections are a valid scene; no person is required for startup.
        for person in message.people:
            if not finite((*xyz(person.pose.position), *xyz(person.velocity.linear))):
                raise ValueError('nonfinite tracked-person position')
    elif kind == 'observations':
        for person in message.people:
            values = (person.confidence, person.bbox_x_min, person.bbox_y_min,
                      person.bbox_x_max, person.bbox_y_max)
            if not finite(values) or not 0 <= person.confidence <= 1:
                raise ValueError('invalid YOLO confidence/bounding box')


class LiveSample:
    """Require advancing, valid source stamps, not replayed/cached messages."""
    def __init__(self, kind, required=3, max_age=1.0):
        self.kind = kind
        self.required = required
        self.max_age = max_age
        self.message = None
        self.stamps = deque(maxlen=required)
        self.received = None
        self.error = 'no message; check publisher/network/domain'

    def update(self, message, now_ns, monotonic):
        self.message, self.received = message, monotonic
        try:
            validate_message(self.kind, message)
            stamp = stamp_ns(message.header.stamp)
            if stamp <= 0 or abs(now_ns - stamp) > self.max_age * 1e9:
                raise ValueError('source timestamp stale/future; check clock synchronization')
            if self.stamps and stamp < self.stamps[-1]:
                self.stamps.clear()
            if not self.stamps or stamp != self.stamps[-1]:
                self.stamps.append(stamp)
            self.error = ''
        except (ValueError, TypeError, IndexError, struct.error) as error:
            self.stamps.clear()
            self.error = str(error)

    def status(self, now_ns, monotonic):
        if self.error:
            return False, self.error
        if (monotonic - self.received > self.max_age or
                abs(now_ns - self.stamps[-1]) > self.max_age * 1e9):
            return False, 'stream stopped/stale; check sensor/network/clocks'
        if len(self.stamps) < self.required:
            return False, f'waiting for {self.required} advancing samples'
        return True, 'fresh, valid, source timestamps advancing'


def validate_rgbd(rgb, depth, color_info, depth_info):
    size = rgb.width, rgb.height
    if any((item.width, item.height) != size
           for item in (depth, color_info, depth_info)):
        raise ValueError('RGB/aligned depth/calibration dimensions differ')
    if abs(stamp_ns(rgb.header.stamp) - stamp_ns(depth.header.stamp)) > 150_000_000:
        raise ValueError('RGB/depth source timestamps differ by more than 0.15 s')
    if color_info.header.frame_id != rgb.header.frame_id:
        raise ValueError('RGB calibration frame differs from RGB frame')
    if depth_info.header.frame_id != depth.header.frame_id:
        raise ValueError('depth calibration frame differs from depth frame')


def validate_yolo(path):
    path = Path(path).expanduser()
    if path.is_file() and path.stat().st_size > 0:
        return
    if path.is_dir():
        models = list(path.glob('*.xml'))
        if models and all(item.with_suffix('.bin').is_file() for item in models):
            return
    raise ValueError(f'missing/empty local checkpoint or OpenVINO XML/BIN: {path}')


def validate_vlm(path):
    path = Path(path).expanduser()
    for filename in ('config.json', 'tokenizer_config.json'):
        with (path / filename).open(encoding='utf-8') as stream:
            json.load(stream)
    if not any((path / name).is_file() for name in ('tokenizer.json', 'vocab.json', 'vocab.txt')):
        raise ValueError(f'missing local tokenizer: {path}')
    indexes = list(path.glob('*.index.json'))
    weights = list(path.glob('*.safetensors')) + list(path.glob('pytorch_model*.bin'))
    if not weights:
        raise ValueError(f'missing local VLM weights: {path}')
    for index in indexes:
        with index.open(encoding='utf-8') as stream:
            for filename in set(json.load(stream).get('weight_map', {}).values()):
                if not (path / filename).is_file():
                    raise ValueError(f'missing model shard: {path / filename}')


def load_rl_config(path):
    import yaml

    path = Path(path).expanduser()
    candidates = (path.parent / 'env_config.yaml', path.parent.parent / 'env_config.yaml')
    config_path = next((item for item in candidates if item.is_file()), candidates[0])
    with config_path.open(encoding='utf-8') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError(f'invalid RL config: {config_path}')
    return config


def check_rl_model(path):
    """Load and predict once on CPU, without creating the agent or publishing."""
    import numpy as np
    from sb3_contrib import RecurrentPPO
    from social_rl.agent_node import _install_numpy_checkpoint_compat
    from social_rl.observation import ObservationConfig, VECTOR_FEATURES
    from social_rl.ros_interface import EnvConfig

    saved = load_rl_config(path)
    EnvConfig.from_deployment_dict(saved.get('env', {}))
    config = ObservationConfig.from_deployment_dict(saved.get('observation', {}))
    with zipfile.ZipFile(Path(path).expanduser()) as archive:
        if not {'data', 'policy.pth'} <= set(archive.namelist()):
            raise ValueError('invalid SB3 checkpoint archive')
    _install_numpy_checkpoint_compat()
    model = RecurrentPPO.load(str(Path(path).expanduser()), device='cpu')
    spaces = model.observation_space.spaces
    if (spaces['grid'].shape != (config.grid_channels, config.grid_size, config.grid_size)
            or spaces['vector'].shape != (VECTOR_FEATURES,) or model.action_space.shape != (2,)):
        raise ValueError('checkpoint observation/action shapes disagree with env_config.yaml')
    observation = {name: np.zeros(space.shape, dtype=space.dtype)
                   for name, space in spaces.items()}
    action, _ = model.predict(observation, episode_start=np.array([True]), deterministic=True)
    if not np.isfinite(action).all():
        raise ValueError('RL test prediction contains NaN/Inf')


def static_checks(args, reporter):
    from ament_index_python.packages import get_package_share_directory
    import yaml

    failed = []

    def check(label, function):
        try:
            function()
            reporter.line('OK', label)
        except Exception as error:
            failed.append(label)
            reporter.line('FAIL', f'{label}: {error}')

    modules = ['rclpy', 'cv2', 'numpy', 'zmq', 'yaml', 'tf2_ros']
    if args.profile not in ('receive', 'rl'):
        modules.append('ultralytics')
    for name in modules:
        check(f'Python dependency {name}', lambda name=name: importlib.import_module(name))
    packages = ['social_camera_zmq', 'social_perception']
    if args.profile in ('vlmrl', 'vlmdwa', 'rl'):
        packages += ['social_rl', 'nav2_bringup', 'linorobot2_navigation', 'rviz2']
    for name in packages:
        check(f'ROS package {name}', lambda name=name: get_package_share_directory(name))
    if args.profile not in ('receive', 'rl'):
        check(f'YOLO local model {args.yolo_model}', lambda: validate_yolo(args.yolo_model))
    if args.profile in ('vlmrl', 'vlmdwa'):
        check(f'VLM local model {args.vlm_model}', lambda: validate_vlm(args.vlm_model))

        def check_cuda():
            import torch
            if not torch.cuda.is_available():
                raise ValueError('CUDA unavailable; check NVIDIA driver and PyTorch build')
            reporter.line('OK', f'CUDA GPU: {torch.cuda.get_device_name(0)}')

        check('VLM CUDA runtime', check_cuda)
        check('VLM Unsloth backend', lambda: getattr(
            importlib.import_module('unsloth'), 'FastVisionModel'))
    if args.profile in ('vlmrl', 'rl'):
        check('RL checkpoint + config + CPU test prediction (no cmd_vel)',
              lambda: check_rl_model(args.model_path))
    if args.profile in ('vlmrl', 'vlmdwa', 'rl'):
        def check_map():
            share = Path(get_package_share_directory('linorobot2_navigation'))
            path = share / 'maps/map_real_vlm_rl.yaml'
            with path.open(encoding='utf-8') as stream:
                config = yaml.safe_load(stream)
            image = Path(config['image'])
            if not image.is_absolute():
                image = path.parent / image
            if not image.is_file():
                raise ValueError(f'missing map image: {image}')
        check('Localization map YAML + image', check_map)
    return not failed


def live_checks(args, reporter):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan
    from tf2_ros import Buffer, TransformListener

    if args.confirm and not sys.stdin.isatty():
        raise ValueError('confirmation requires an interactive terminal; no controller started')
    rclpy.init(args=[])
    node = Node('laptop_system_warmup')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    env = load_rl_config(args.model_path).get('env', {}) if args.model_path else {}
    odom_topic = env.get('odom_topic', '/odom')
    scan_topic = env.get('scan_topic', '/scan')
    robot_frame = env.get('robot_frame', 'base_link')
    topics = {
        '/camera/color/image_raw': ('rgb', Image),
        '/camera/aligned_depth_to_color/image_raw': ('depth', Image),
        '/camera/color/camera_info': ('info', CameraInfo),
        '/camera/aligned_depth_to_color/camera_info': ('info', CameraInfo),
    }
    if args.profile != 'receive':
        topics.update({
            '/odom/unfiltered': ('odom', Odometry),
            '/imu/data': ('imu', Imu),
            odom_topic: ('odom', Odometry),
        })
    if args.profile in ('vlmrl', 'vlmdwa', 'rl'):
        topics[scan_topic] = 'scan', LaserScan
    if args.with_perception:
        from social_perception.msg import People, PeopleObservations
        topics['/people/tracks'] = 'people', People
        topics['/people_observations'] = 'observations', PeopleObservations
    samples = {topic: LiveSample(kind) for topic, (kind, _) in topics.items()}
    subscriptions = [node.create_subscription(
        message_type, topic,
        lambda msg, topic=topic: samples[topic].update(
            msg, node.get_clock().now().nanoseconds, time.monotonic()),
        qos_profile_sensor_data) for topic, (_, message_type) in topics.items()]
    vlm_results = []
    if args.with_vlm:
        from social_perception.msg import VlmPersonStates
        subscriptions.append(node.create_subscription(
            VlmPersonStates, '/social_perception/vlm_person_states',
            lambda message: vlm_results.__setitem__(slice(None), [message]), 10))

    def evaluate():
        now, monotonic = node.get_clock().now().nanoseconds, time.monotonic()
        checks = {}
        for topic, sample in samples.items():
            valid, detail = sample.status(now, monotonic)
            publishers = node.get_publishers_info_by_topic(topic)
            if len(publishers) > 1:
                valid, detail = False, 'multiple publishers; stop the duplicate data source'
            elif valid and publishers:
                publisher = publishers[0]
                name = f'{publisher.node_namespace.rstrip("/")}/{publisher.node_name}'
                detail += f'; publisher {name}'
            elif not publishers:
                valid, detail = False, 'no publisher discovered; check node/network/domain'
            checks[topic] = valid, detail

        def checked(label, function):
            try:
                detail = function()
                checks[label] = True, detail or 'valid'
            except Exception as error:
                checks[label] = False, str(error)

        def paired_camera():
            validate_rgbd(*(samples[topic].message for topic in list(topics)[:4]))
            return 'RGB/depth aligned size, calibration and timestamps match'
        if all(checks[topic][0] for topic in list(topics)[:4]):
            checked('RGB-D pair', paired_camera)

        def tf_check(target, topic):
            sample = samples[topic].message
            if sample is None:
                raise ValueError(f'waiting for {topic}')
            buffer.lookup_transform(
                target, sample.header.frame_id, Time.from_msg(sample.header.stamp))
            return f'{target} <- {sample.header.frame_id} at sensor timestamp'
        if args.profile != 'receive':
            checked('TF camera -> robot', lambda: tf_check(
                robot_frame, '/camera/color/image_raw'))
            checked('TF camera -> odom', lambda: tf_check('odom', '/camera/color/image_raw'))
            checked('TF IMU -> robot', lambda: tf_check(robot_frame, '/imu/data'))
            if scan_topic in samples:
                checked('TF LiDAR -> robot', lambda: tf_check(robot_frame, scan_topic))

            def mcu_link():
                sources = {(entry.node_namespace, entry.node_name)
                           for entry in node.get_publishers_info_by_topic('/odom/unfiltered')}
                sinks = {(entry.node_namespace, entry.node_name)
                         for entry in node.get_subscriptions_info_by_topic('/cmd_vel')}
                if not sources.intersection(sinks):
                    raise ValueError('MCU odom publisher not discovered as /cmd_vel subscriber')
                if not checks['/odom/unfiltered'][0] or not checks['/imu/data'][0]:
                    raise ValueError('waiting for valid raw odometry and IMU from robot')
                return 'MCU raw data live + /cmd_vel subscriber (functional micro-ROS link)'
            checked('micro-ROS / MCU link', mcu_link)
        if args.with_vlm:
            def vlm_output():
                publishers = node.get_publishers_info_by_topic(
                    '/social_perception/vlm_person_states')
                if len(publishers) != 1:
                    raise ValueError(
                        'expected one VLM result publisher; check missing/duplicate node')
                observations = samples['/people_observations'].message
                if observations is None:
                    raise ValueError('waiting for YOLO observations')
                if not observations.people:
                    return 'publisher present; empty scene, no inference result required'
                if not vlm_results:
                    raise ValueError('people visible; waiting for first VLM inference result')
                message = vlm_results[-1]
                age = (now - stamp_ns(message.inference_stamp)) * 1e-9
                if not 0 <= age <= float(env.get('vlm_state_timeout', 6.0)):
                    raise ValueError('VLM inference result stale; check VLM log')
                if not message.raw_response.strip() or 'Inference Error:' in message.raw_response:
                    raise ValueError('VLM inference failed/empty; check VLM log')
                return 'publisher present + fresh inference result'
            checked('VLM output', vlm_output)
        if args.profile in ('vlmrl', 'vlmdwa', 'rl'):
            publishers = node.get_publishers_info_by_topic('/cmd_vel')
            checks['Controller ownership'] = (
                not publishers, 'no competing /cmd_vel publisher' if not publishers else
                'another /cmd_vel publisher is active; stop the other controller')
        return checks

    invalid_since = time.monotonic()
    announced = False
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            checks = evaluate()
            for label, (ready, detail) in checks.items():
                reporter.show(label, ready, detail)
            ready = all(value[0] for value in checks.values())
            if ready:
                invalid_since = None
                if not args.confirm:
                    return True
                if not announced:
                    reporter.line(
                        'SUCCESS', 'Warm-up passed. Press Enter to start; Ctrl+C to cancel.')
                    announced = True
            else:
                if announced:
                    reporter.line(
                        'WAIT', 'Readiness lost; Enter is blocked until all checks pass again.')
                announced = False
                if invalid_since is None:
                    invalid_since = time.monotonic()
                if time.monotonic() - invalid_since >= args.timeout:
                    for label, (valid, detail) in checks.items():
                        if not valid:
                            reporter.line('FAIL', f'{label}: {detail}')
                    return False
            if args.confirm and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if line == '':
                    raise ValueError('terminal closed; startup cancelled')
                if ready and not line.strip():
                    # Require all live checks to stay OK continuously for 2.0 s
                    # after Enter before handing control to the controller.
                    confirm_recheck_s = 2.0
                    reporter.line(
                        'WAIT',
                        f'Confirming stability for {confirm_recheck_s:.1f} s before starting...')
                    recheck_deadline = time.monotonic() + confirm_recheck_s
                    stable = True
                    while rclpy.ok():
                        remaining = recheck_deadline - time.monotonic()
                        if remaining <= 0:
                            break
                        rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
                        checks = evaluate()
                        for label, (item_ready, detail) in checks.items():
                            reporter.show(label, item_ready, detail)
                        if not all(value[0] for value in checks.values()):
                            stable = False
                            announced = False
                            reporter.line(
                                'WAIT',
                                'Readiness lost during 2.0 s final check; Enter is blocked.')
                            break
                    if stable and rclpy.ok() and all(value[0] for value in evaluate().values()):
                        return True
                    continue
                reporter.line('WAIT', 'Press Enter only when all checks show OK.')
        return False
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('static', 'live'))
    parser.add_argument('--profile', required=True,
                        choices=('receive', 'perception', 'vlmrl', 'vlmdwa', 'rl'))
    parser.add_argument('--yolo-model', default='')
    parser.add_argument('--vlm-model', default='')
    parser.add_argument('--model-path', default='')
    # Diagnostic wall-clock limit, seconds > 0, per continuous failing check period.
    # Source/receive freshness is 1 s and requires three advancing samples.
    parser.add_argument('--timeout', type=float, default=600.0)
    parser.add_argument('--with-perception', action='store_true')
    parser.add_argument('--with-vlm', action='store_true')
    parser.add_argument('--confirm', action='store_true')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('--timeout must be finite and positive')
    reporter = Reporter()
    try:
        passed = (static_checks(args, reporter) if args.stage == 'static'
                  else live_checks(args, reporter))
        return 0 if passed else 1
    except KeyboardInterrupt:
        reporter.line('FAIL', 'Warm-up cancelled; no new controller started.')
        return 130
    except Exception as error:
        reporter.line('FAIL', f'Warm-up: {type(error).__name__}: {error}')
        return 1


if __name__ == '__main__':
    sys.exit(main())
