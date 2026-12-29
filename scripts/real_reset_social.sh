#!/usr/bin/env bash
# Reset the real RL/DWA controller, EKF and AMCL after manually placing the robot.
set -eo pipefail

usage() {
    echo "Usage: bash scripts/real_reset_social.sh [vlmrl|vlmdwa] [X Y YAW]"
    echo "No arguments: use the same initial pose as sim_reset_social.sh."
    echo "Coordinates: map-frame metres/metres/radians; no physical robot motion."
    echo "Auto-detects RL/DWA if omitted; manually place the robot before running."
}
profile=auto
case "${1:-}" in
    vlmrl|vlmdwa) profile="$1"; shift ;;
esac
case $# in
    0) ;;
    1)
        case "$1" in
            -h|--help) usage; exit 0 ;;
            *) usage >&2; exit 2 ;;
        esac ;;
    3)
        INITIAL_POSE_X="$1"
        INITIAL_POSE_Y="$2"
        INITIAL_POSE_YAW="$3" ;;
    *) usage >&2; exit 2 ;;
esac

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$workspace_dir/install/setup.bash"
set -u
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0

# Serialize resets; retain the lock file so concurrent callers share one inode.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/social_real_pose_reset_${UID}_${ROS_DOMAIN_ID}.lock"
if ! flock -n 9; then
    echo 'Another real pose reset is running.' >&2
    exit 1
fi

# Map-frame m/m/rad; same no-argument defaults as sim_reset_social.sh.
INITIAL_POSE_X="${INITIAL_POSE_X:-0.869750}"
INITIAL_POSE_Y="${INITIAL_POSE_Y:--0.206514}"
INITIAL_POSE_YAW="${INITIAL_POSE_YAW:--0.361751}"

/usr/bin/python3 - "$INITIAL_POSE_X" "$INITIAL_POSE_Y" "$INITIAL_POSE_YAW" "$profile" <<'PY'
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from rclpy.parameter import Parameter
from rclpy.time import Time
from robot_localization.srv import SetPose
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

x, y, yaw = map(float, sys.argv[1:4])
profile = sys.argv[4]
if not all(math.isfinite(value) for value in (x, y, yaw)):
    raise ValueError('Initial pose must contain finite x, y and yaw')

rclpy.init()
node = rclpy.create_node(
    'real_reset_social',
    parameter_overrides=[Parameter('use_sim_time', value=False)])
try:
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    estimates = []
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', estimates.append, 10)
    client = node.create_client(GetState, '/amcl/get_state')
    controllers = {
        'vlmrl': '/social_rl_agent/hold_for_pose_reset',
        'vlmdwa': '/vlm_dwa_replanner/hold_for_pose_reset',
    }
    candidates = {name: node.create_client(SetBool, path)
                  for name, path in controllers.items() if profile in ('auto', name)}
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:
        ready = [(name, service) for name, service in candidates.items()
                 if service.service_is_ready()]
        if len(ready) > 1:
            raise RuntimeError('Both RL and DWA are running; stop the unused pipeline')
        if ready:
            profile, hold = ready[0]
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    else:
        raise RuntimeError('No reset service found; start/restart the updated RL or DWA pipeline')
    print(f'Resetting {profile} controller, EKF and AMCL.')
    set_pose = node.create_client(SetPose, '/set_pose')
    for service in (hold, set_pose):
        if not service.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'Missing {service.srv_name}; start the real navigation pipeline')
    deadline = time.monotonic() + 15.0
    if not client.wait_for_service(timeout_sec=10.0):
        raise RuntimeError('AMCL is unavailable; start the real navigation pipeline first')
    while time.monotonic() < deadline:
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        response = future.result() if future.done() else None
        if (response is not None
                and response.current_state.id == State.PRIMARY_STATE_ACTIVE
                and publisher.get_subscription_count() > 0):
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    else:
        raise RuntimeError('AMCL is not active or has no /initialpose subscription')

    def call(service, request):
        future = service.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        response = future.result() if future.done() else None
        if response is None:
            raise RuntimeError(f'{service.srv_name} did not respond')
        if service is hold and not response.success:
            if not (request.data
                    and response.message == 'pose reset already holds the controller'):
                raise RuntimeError(response.message)
        return response

    def near_pose(position, orientation, distance_limit, yaw_limit):
        angle = math.atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y**2 + orientation.z**2)) - yaw
        return (math.hypot(position.x - x, position.y - y) <= distance_limit
                and abs(math.atan2(math.sin(angle), math.cos(angle))) <= yaw_limit)

    # Clear the old goal and await the selected controller's stop acknowledgement.
    # Failed resets deliberately leave control held, just like the sim helper.
    try:
        call(hold, SetBool.Request(data=True))
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        pose.pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.pose.orientation.w = math.cos(yaw / 2.0)
        # Same uncertainty as simulation: m^2 for x/y, rad^2 for yaw.
        pose.pose.covariance[0] = pose.pose.covariance[7] = 0.05
        pose.pose.covariance[35] = 0.02
        # Seed the filtered odometry in odom, then AMCL in map, as in sim.
        # Raw MCU odometry is velocity-only input to this workspace's EKF.
        call(set_pose, SetPose.Request(pose=pose))
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                odom = buffer.lookup_transform('odom', 'base_footprint', Time())
                if (Time.from_msg(odom.header.stamp) >= Time.from_msg(pose.header.stamp)
                        and near_pose(odom.transform.translation, odom.transform.rotation,
                                      0.05, math.radians(1.0))):
                    break
            except TransformException:
                pass
        else:
            raise RuntimeError('EKF odom -> base_footprint did not settle')

        pose.header.frame_id = 'map'
        pose.header.stamp = node.get_clock().now().to_msg()
        estimates.clear()
        publisher.publish(pose)
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (not estimates or Time.from_msg(estimates[-1].header.stamp)
                    < Time.from_msg(pose.header.stamp)):
                continue
            try:
                transform = buffer.lookup_transform(
                    'map', 'base_footprint', Time()).transform
            except TransformException:
                continue
            estimate = estimates[-1].pose.pose
            if (near_pose(estimate.position, estimate.orientation, 0.10, math.radians(3.0))
                    and near_pose(transform.translation, transform.rotation,
                                  0.10, math.radians(3.0))):
                break
        else:
            raise RuntimeError('AMCL/map TF did not settle; check physical pose and LiDAR')
        call(hold, SetBool.Request(data=False))
    except BaseException:
        print('Reset failed; controller was not released. Fix the issue and retry.', file=sys.stderr)
        raise
    print(f'Reset verified: map x={x}, y={y}, yaw={yaw}; waiting for a new goal.')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY
