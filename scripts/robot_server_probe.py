#!/usr/bin/env python3
"""Read-only probes executed inside the existing robot containers."""

from collections import deque
import json
import math
import os
import select
import sys
import time


PREFIX = 'ROBOT_CHECK '


def emit(checks):
    print(PREFIX + json.dumps(checks), flush=True)


def stopping(deadline):
    # Docker exec keeps stdin open; closing it stops the probe without a PID file.
    return (time.monotonic() >= deadline or
            (select.select([sys.stdin], [], [], 0)[0] and not sys.stdin.readline()))


def finite(values):
    return all(math.isfinite(value) for value in values)


def xyz(value):
    return value.x, value.y, value.z


def validate_ros(kind, message):
    if not message.header.frame_id.strip():
        raise ValueError('frame_id rong')
    if kind == 'odom':
        pose, twist = message.pose.pose, message.twist.twist
        quaternion = (*xyz(pose.orientation), pose.orientation.w)
        if (not message.child_frame_id.strip() or
                not finite((*xyz(pose.position), *quaternion, *xyz(twist.linear),
                            *xyz(twist.angular), *message.pose.covariance,
                            *message.twist.covariance)) or
                not math.isclose(sum(v * v for v in quaternion), 1.0, abs_tol=0.05)):
            raise ValueError('odom co NaN/Inf, quaternion sai hoac thieu child_frame_id')
    elif kind == 'imu':
        if (not finite((*xyz(message.angular_velocity),
                        *xyz(message.linear_acceleration),
                        *message.angular_velocity_covariance,
                        *message.linear_acceleration_covariance)) or
                message.angular_velocity_covariance[0] == -1):
            raise ValueError('IMU co NaN/Inf hoac khong co angular velocity')
    elif kind == 'scan':
        if (not finite((message.angle_min, message.angle_max, message.angle_increment,
                        message.range_min, message.range_max)) or
                message.angle_increment <= 0 or message.range_min < 0 or
                message.range_max <= message.range_min or not any(
                    v == math.inf or (math.isfinite(v) and
                                     message.range_min <= v <= message.range_max)
                    for v in message.ranges)):
            raise ValueError('LiDAR sai range/angle hoac khong co tia hop le')


class Sample:
    """Three advancing source stamps, bounded by source and receive age in seconds."""

    def __init__(self, max_age):
        self.max_age = max_age
        self.stamps = deque(maxlen=3)
        self.received = 0.0
        self.error = 'chua nhan du lieu; kiem tra thiet bi, publisher va ROS_DOMAIN_ID'
        self.message = None

    def update(self, stamp, now_ns, validate, message=None):
        self.message = message
        self.received = time.monotonic()
        try:
            validate()
            if stamp <= 0 or abs(now_ns - stamp) > self.max_age * 1e9:
                raise ValueError(f'timestamp cu/tuong lai (gioi han {self.max_age}s); kiem tra dong ho')
            if self.stamps and stamp < self.stamps[-1]:
                self.stamps.clear()
            if not self.stamps or stamp != self.stamps[-1]:
                self.stamps.append(stamp)
            self.error = ''
        except (ValueError, TypeError, KeyError, IndexError) as error:
            self.stamps.clear()
            self.error = str(error)

    def status(self, now_ns):
        if self.error:
            return False, self.error
        if (time.monotonic() - self.received > self.max_age or
                abs(now_ns - self.stamps[-1]) > self.max_age * 1e9):
            return False, f'du lieu ngung/cu qua {self.max_age}s; kiem tra ket noi va dong ho'
        if len(self.stamps) < 3:
            return False, 'dang cho 3 mau co timestamp tang'
        return True, f'du lieu hop le, timestamp tang, tuoi <= {self.max_age}s'


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def probe_base(deadline):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=[])
    node = Node('robot_server_readiness')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    odom_topic = os.environ.get('ODOM_TOPIC', '/odom')
    lidar = os.environ.get('LINOROBOT2_LASER_SENSOR', 'ld19') not in ('', 'none')
    topics = {'/odom/unfiltered': ('micro_ros_agent', 'odom', Odometry),
              '/imu/data': ('micro_ros_agent', 'imu', Imu),
              odom_topic: ('robot_base', 'odom', Odometry)}
    if lidar:
        topics['/scan'] = 'robot_base', 'scan', LaserScan
    samples = {topic: Sample(0.5) for topic in topics}

    def receive(topic, kind, message):
        samples[topic].update(
            stamp_ns(message.header.stamp), node.get_clock().now().nanoseconds,
            lambda: validate_ros(kind, message), message)

    subscriptions = [node.create_subscription(
        kind, topic, lambda msg, topic=topic, name=name: receive(topic, name, msg),
        qos_profile_sensor_data) for topic, (_, name, kind) in topics.items()]
    last_emit = 0.0
    try:
        while not stopping(deadline):
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() - last_emit < 0.2:
                continue
            last_emit = time.monotonic()
            now = node.get_clock().now().nanoseconds
            checks = {name: {} for name in ('micro_ros_agent', 'robot_base')}
            for topic, (service, _, _) in topics.items():
                result = samples[topic].status(now)
                count = len(node.get_publishers_info_by_topic(topic))
                if count != 1:
                    result = False, f'phat hien {count} publisher; can dung 1 publisher'
                checks[service][topic] = result
            sources = {(p.node_namespace, p.node_name) for p in
                       node.get_publishers_info_by_topic('/odom/unfiltered')}
            sinks = {(p.node_namespace, p.node_name) for p in
                     node.get_subscriptions_info_by_topic('/cmd_vel')
                     if p.topic_type == 'geometry_msgs/msg/Twist'}
            checks['micro_ros_agent']['MCU /cmd_vel'] = (
                bool(sources & sinks),
                'MCU co subscriber geometry_msgs/Twist tren /cmd_vel' if sources & sinks else
                'MCU publisher /odom/unfiltered chua duoc phat hien la subscriber /cmd_vel; '
                'kiem tra firmware/serial/baudrate')
            frames = {'TF camera': ('base_link', 'camera_color_optical_frame', False),
                      'TF odom': ('odom', 'base_link', True)}
            for topic, label in (('/imu/data', 'TF IMU'), ('/scan', 'TF LiDAR')):
                if topic in samples:
                    message = samples[topic].message
                    frames[label] = 'base_link', message.header.frame_id if message else '', False
            for label, (target, source, dynamic) in frames.items():
                try:
                    if not source:
                        raise ValueError('chua co frame tu sensor')
                    transform = buffer.lookup_transform(target, source, Time())
                    if dynamic and abs(now - stamp_ns(transform.header.stamp)) > 500_000_000:
                        raise ValueError('TF odom cu/tuong lai qua 0.5s; kiem tra EKF')
                    checks['robot_base'][label] = True, f'{target} <- {source}'
                except Exception as error:
                    checks['robot_base'][label] = False, str(error)
            if not lidar:
                checks['robot_base']['LiDAR'] = True, 'SKIP: LiDAR tat trong cau hinh'
            emit(checks)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def validate_packet(header, payload, depth):
    import cv2
    import numpy as np

    encoding = '16UC1; png' if depth else 'bgr8; jpeg'
    if header.get('version') != 1 or header.get('encoding') != encoding:
        raise ValueError(f'sai protocol/encoding; can {encoding}')
    if not header.get('frame_id', '').strip():
        raise ValueError('camera thieu frame_id')
    image = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_UNCHANGED)
    if image is None or image.shape[:2] != (header['height'], header['width']):
        raise ValueError('JPEG/PNG hong hoac kich thuoc khong khop header')
    if depth:
        if image.dtype != np.uint16 or image.ndim != 2:
            raise ValueError('depth khong phai 16-bit millimetre')
        if not np.any((image > 0) & (image < 65535)):
            raise ValueError('depth khong co khoang cach hop le; kiem tra camera/goc nhin')
    elif image.dtype != np.uint8 or image.ndim != 3 or image.shape[2] != 3:
        raise ValueError('RGB khong phai anh 3 kenh uint8')


def validate_calibration(info, image):
    if (info['width'], info['height']) != (image['width'], image['height']):
        raise ValueError('kich thuoc CameraInfo khong khop anh')
    k = info['k']
    if len(k) != 9 or not finite(k) or k[0] <= 0 or k[4] <= 0:
        raise ValueError('CameraInfo chua calibrate (fx/fy phai > 0)')
    if info['header']['frame_id'] != image['frame_id']:
        raise ValueError('CameraInfo frame khong khop anh')


def probe_camera(deadline):
    import zmq

    mode = os.environ.get('CAMERA_MODE', 'realsense')
    if mode not in ('realsense', 'webcam'):
        raise ValueError(f'CAMERA_MODE={mode}: khong co camera de kiem tra')
    context = zmq.Context()
    socket = context.socket(zmq.SUB)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.RCVHWM, 24)
    socket.setsockopt(zmq.SUBSCRIBE, b'camera.')
    port = int(os.environ.get('ZMQ_CAMERA_PORT', '5555'))
    socket.connect(f'tcp://127.0.0.1:{port}')
    samples = {'RGB / ZeroMQ': Sample(1.0)}
    if mode == 'realsense':
        samples['Depth / ZeroMQ'] = Sample(1.0)
    infos, packet_error = {}, ''
    last_emit = 0.0
    try:
        while not stopping(deadline):
            if socket.poll(50):
                try:
                    parts = socket.recv_multipart()
                    if len(parts) != 3:
                        raise ValueError('ZeroMQ packet phai co 3 phan')
                    topic, encoded, payload = parts
                    header = json.loads(encoded)
                    if topic == b'camera.info.v1':
                        if header.get('version') != 1:
                            raise ValueError('CameraInfo protocol khong phai v1')
                        infos[header['stream']] = header['camera_info']
                    elif topic in (b'camera.rgb.v1', b'camera.depth.v1'):
                        depth = topic == b'camera.depth.v1'
                        label = 'Depth / ZeroMQ' if depth else 'RGB / ZeroMQ'
                        if label in samples:
                            samples[label].update(
                                int(header['capture_time_ns']), time.time_ns(),
                                lambda: validate_packet(header, payload, depth), header)
                    if topic in (b'camera.rgb.v1', b'camera.depth.v1'):
                        packet_error = ''
                except Exception as error:
                    packet_error = f'ZeroMQ packet loi: {error}'
            if time.monotonic() - last_emit < 0.2:
                continue
            last_emit = time.monotonic()
            checks = {label: sample.status(time.time_ns()) for label, sample in samples.items()}
            sender_ready = checks['RGB / ZeroMQ'][0] and not packet_error
            checks['ZeroMQ sender'] = (
                sender_ready, packet_error or (
                    f'anh that qua tcp://127.0.0.1:{port}' if sender_ready else
                    f'chua nhan RGB hop le qua tcp://127.0.0.1:{port}; '
                    'heartbeat/status khong chung minh camera hoat dong'))
            if mode == 'realsense':
                try:
                    rgb, depth = (samples[label].message for label in samples)
                    if not rgb or not depth:
                        raise ValueError('dang cho ca RGB va aligned depth')
                    for stream, image in (('color', rgb), ('depth', depth)):
                        if stream not in infos:
                            raise ValueError(f'chua co CameraInfo {stream}')
                        validate_calibration(infos[stream], image)
                    if (rgb['width'], rgb['height']) != (depth['width'], depth['height']):
                        raise ValueError('depth chua align theo kich thuoc RGB')
                    if abs(rgb['capture_time_ns'] - depth['capture_time_ns']) > 150_000_000:
                        raise ValueError('RGB/depth lech timestamp qua 0.15s')
                    checks['RGB-D / calibration'] = True, 'RGB-D aligned, CameraInfo hop le'
                except Exception as error:
                    checks['RGB-D / calibration'] = False, str(error)
            else:
                checks['Depth / calibration'] = True, 'SKIP: webcam chi co RGB, khong du RGB-D cho VLM-RL'
            emit({'robot_camera': checks})
    finally:
        socket.close()
        context.term()


def main():
    mode, duration = sys.argv[1:]
    try:
        {'base': probe_base, 'camera': probe_camera}[mode](time.monotonic() + float(duration))
    except Exception as error:
        print(f'Probe {mode} failed: {type(error).__name__}: {error}', file=sys.stderr, flush=True)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
