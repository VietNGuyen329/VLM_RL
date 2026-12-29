#!/usr/bin/env bash
# Reset the robot and replay a social test case.

WALKING_SCENARIO=""
WAITING_SCENARIO=false

usage() {
    echo "Usage: bash $0 [walking1 | walking2 | waiting | talking | walking | sim_resetpose_walking | X Y YAW]"
    echo "talking: same walking robot pose; two stationary people face each other ahead."
    echo "waiting: reset near the right bookshelf; one stationary person faces the shelf."
    echo "walking1: reset to the saved walking pose, then spawn the crossing cycle."
    echo "walking2: same robot pose; a person approaches head-on, turns, and walks away."
    echo "walking / sim_resetpose_walking: aliases for walking1."
    echo "No arguments: reset only to the original start. X Y YAW: reset only (map m/m/rad)."
}

case $# in
    0) ;;
    1)
        case "$1" in
            waiting)
                WAITING_SCENARIO=true
                # Map m/m/rad: move 2 m forward (+X), 0.7 m right (-Y).
                # Existing world->map translation is (-3,0), with zero yaw.
                INITIAL_POSE_X="${INITIAL_POSE_X:-3.5}"
                INITIAL_POSE_Y="${INITIAL_POSE_Y:--5.9}"
                INITIAL_POSE_YAW="${INITIAL_POSE_YAW:-0.0}"
                ;;
            walking1|walking2|talking|walking|sim_resetpose_walking)
                WALKING_SCENARIO=walking1
                if [[ "$1" == walking2 || "$1" == talking ]]; then
                    WALKING_SCENARIO="$1"
                fi
                # Captured Gazebo pose converted to map; env overrides remain available.
                INITIAL_POSE_X="${INITIAL_POSE_X:-0.677991450}"
                INITIAL_POSE_Y="${INITIAL_POSE_Y:--2.435525640}"
                INITIAL_POSE_YAW="${INITIAL_POSE_YAW:--0.023647467}"
                ;;
            -h|--help) usage; exit 0 ;;
            *) usage >&2; exit 2 ;;
        esac
        ;;
    3)
        INITIAL_POSE_X="$1"
        INITIAL_POSE_Y="$2"
        INITIAL_POSE_YAW="$3"
        ;;
    *) usage >&2; exit 2 ;;
esac

WORKSPACE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$WORKSPACE/install/setup.bash"
set -euo pipefail

# Match run_social_sim.sh: keep this command on the simulation ROS domain.
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1

# Keep the lock file: unlinking it could let two reset processes own different
# locks. The inherited descriptor releases the lock when this command exits.
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/social_sim_pose_reset_${UID}_${ROS_DOMAIN_ID}.lock"
if ! flock -n 9; then
    echo "Another pose reset command is running; wait for it to finish." >&2
    exit 1
fi

# Map-frame metres/metres/radians; same defaults as run_social_sim.sh.
INITIAL_POSE_X="${INITIAL_POSE_X:-0.869750}"
INITIAL_POSE_Y="${INITIAL_POSE_Y:--0.206514}"
INITIAL_POSE_YAW="${INITIAL_POSE_YAW:--0.361751}"

/usr/bin/python3 - "$INITIAL_POSE_X" "$INITIAL_POSE_Y" "$INITIAL_POSE_YAW" <<'PY'
import math
import sys
import time

import rclpy
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.parameter import Parameter
from rclpy.time import Time
from social_rl.gazebo_world import GazeboWorld
from social_rl.ros_interface import quaternion_to_yaw
from std_srvs.srv import Empty, SetBool
from tf2_ros import Buffer, TransformException, TransformListener

x, y, yaw = map(float, sys.argv[1:])
if not all(math.isfinite(value) for value in (x, y, yaw)):
    raise ValueError('Initial pose must contain finite x, y and yaw')

rclpy.init()
node = rclpy.create_node(
    'reset_social_sim_pose',
    parameter_overrides=[Parameter('use_sim_time', value=True)])
try:
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    world = GazeboWorld(node, buffer)
    hold = node.create_client(SetBool, '/social_rl_agent/hold_for_pose_reset')
    get_state = node.create_client(GetEntityState, '/get_entity_state')
    nomotion = node.create_client(Empty, '/request_nomotion_update')
    initial_pose = node.create_publisher(
        PoseWithCovarianceStamped, '/initialpose', 10)
    amcl_poses = []
    node.create_subscription(
        PoseWithCovarianceStamped, '/amcl_pose', amcl_poses.append, 10)
    world.wait_for_services()
    for client in (hold, get_state):
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError(f'Missing {client.srv_name}; restart the updated simulation')

    def call(client, request):
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'{client.srv_name} did not respond')
        response = future.result()
        if not response.success:
            message = getattr(response, 'message',
                              getattr(response, 'status_message', 'request failed'))
            if (client is hold and request.data
                    and message == 'pose reset already holds the controller'):
                # The previous reset may have failed and deliberately left
                # control held. Our process lock makes retrying it exclusive.
                print('Controller is already held; retrying pose reset.', flush=True)
            else:
                raise RuntimeError(f'{client.srv_name}: {message}')
        return response

    def settle(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    state_request = GetEntityState.Request()
    state_request.name = 'linorobot2'
    state_request.reference_frame = 'world'
    # Only the controller publishes velocity. Clear its goal and await its
    # stop acknowledgement before touching Gazebo; never inject a competing goal.
    call(hold, SetBool.Request(data=True))
    try:
        settle(0.5)  # Let the zero command stop the wheels before pausing.
        state = call(get_state, state_request).state
        world_x, world_y, world_yaw = world.map_to_world(x, y, yaw)
        for attempt in range(3):
            try:
                # Reuse the resting height instead of dropping from z=0.35.
                world.teleport_robot(
                    x, y, yaw, z=state.pose.position.z, seed_frame='odom',
                    resume_physics=False)
            finally:
                world.unpause()
            settle(1.0)  # Allow contact physics and localization to settle.
            state = call(get_state, state_request).state
            position_error = math.hypot(
                state.pose.position.x - world_x, state.pose.position.y - world_y)
            angle = quaternion_to_yaw(state.pose.orientation) - world_yaw
            yaw_error = abs(math.atan2(math.sin(angle), math.cos(angle)))
            # Verify true Gazebo pose, independent of AMCL's estimated pose.
            if position_error <= 0.01 and yaw_error <= math.radians(1.0):
                break
        else:
            raise RuntimeError(
                f'Pose did not settle: error={position_error:.3f} m, '
                f'{math.degrees(yaw_error):.2f} deg')

        # Seed AMCL only after the EKF jump has reached TF. Sending /initialpose
        # during that jump lets AMCL mistake the reset for robot motion.
        deadline = time.monotonic() + 10.0
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                odom_tf = buffer.lookup_transform(
                    'odom', 'base_footprint', Time())
                odom = odom_tf.transform
                angle = quaternion_to_yaw(odom.rotation) - yaw
                if (initial_pose.get_subscription_count() > 0
                        and math.hypot(odom.translation.x - x,
                                       odom.translation.y - y) <= 0.05
                        and abs(math.atan2(math.sin(angle), math.cos(angle)))
                        <= math.radians(1.0)):
                    break
            except TransformException:
                pass
            if time.monotonic() >= deadline:
                raise RuntimeError('EKF pose did not settle or AMCL is unavailable')

        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = 'map'
        # Use an available TF timestamp, not a clock tick newer than EKF TF.
        pose.header.stamp = odom_tf.header.stamp
        pose.pose.pose.position.x, pose.pose.pose.position.y = x, y
        pose.pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.pose.orientation.w = math.cos(yaw / 2.0)
        pose.pose.covariance[0] = pose.pose.covariance[7] = 0.05
        pose.pose.covariance[35] = 0.02
        amcl_poses.clear()
        initial_pose.publish(pose)
        if not nomotion.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('AMCL /request_nomotion_update is unavailable')

        # Check localization as well as Gazebo: allow 0.10 m / 3 deg for scan
        # matching, and require a new AMCL estimate before trusting map TF.
        deadline = time.monotonic() + 10.0
        localization_error = 'no fresh AMCL estimate / map TF'
        next_update = 0.0
        update_future = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            # A held robot may never cross AMCL's motion threshold. Request
            # another scan update so an older first estimate cannot stall reset.
            if (time.monotonic() >= next_update
                    and (update_future is None or update_future.done())):
                update_future = nomotion.call_async(Empty.Request())
                next_update = time.monotonic() + 1.0
            if (not amcl_poses
                    or Time.from_msg(amcl_poses[-1].header.stamp)
                    < Time.from_msg(pose.header.stamp)):
                continue
            try:
                transform = buffer.lookup_transform(
                    'map', 'base_footprint', Time()).transform
            except TransformException:
                continue
            estimate = amcl_poses[-1].pose.pose
            errors = []
            for px, py, orientation in (
                    (estimate.position.x, estimate.position.y, estimate.orientation),
                    (transform.translation.x, transform.translation.y, transform.rotation)):
                angle = quaternion_to_yaw(orientation) - yaw
                errors.append((math.hypot(px - x, py - y),
                               abs(math.atan2(math.sin(angle), math.cos(angle)))))
            localization_error = str([
                (round(distance, 3), round(math.degrees(angle), 2))
                for distance, angle in errors])
            if all(distance <= 0.10 and angle <= math.radians(3.0)
                   for distance, angle in errors):
                break
        else:
            raise RuntimeError(
                f'Localization did not settle: AMCL/TF errors (m, deg)={localization_error}')
        call(hold, SetBool.Request(data=False))
    except Exception:
        print('Reset failed; controller remains held. Fix the error and verify the scene.',
              file=sys.stderr)
        raise
    print(f'Reset verified: map x={x}, y={y}, yaw={yaw}; waiting for a new goal.')
finally:
    node.destroy_node()
    rclpy.shutdown()
PY

if [[ "$WAITING_SCENARIO" == true ]]; then
    # World m/m/rad: +2 m forward, +0.5 m away from the south wall.
    # Move farther along +X to increase the resulting robot/person gap by 1 m.
    timeout 15s ros2 topic pub --once --wait-matching-subscriptions 1 \
        /animated_people/scenario std_msgs/msg/String \
        '{"data":"waiting pose 3.535182321 -5.3 -1.570796327"}'
fi

if [[ -n "$WALKING_SCENARIO" ]]; then
    # Same A/B and input speeds as the existing walking command.
    # Its world-X offset and 0.85 speed scaling are applied below once.
    set -- 2.5 -5.6 2.5 0.6 0.8 1.0 1.2 1.4
MESSAGE="$(python3 - "$WALKING_SCENARIO" \
    "$INITIAL_POSE_X" "$INITIAL_POSE_Y" "$INITIAL_POSE_YAW" "$@" <<'PY'
import json
import math
import os
import sys

try:
    scenario = sys.argv[1]
    robot_pose = list(map(float, sys.argv[2:5]))
    values = list(map(float, sys.argv[5:]))
    shift_x = float(os.environ.get('WALKING_SHIFT_X', '-1.0'))
except ValueError:
    sys.exit('Coordinates, speeds and WALKING_SHIFT_X must be numbers.')
if not all(math.isfinite(value) for value in [*values, shift_x]):
    sys.exit('Coordinates, speeds and WALKING_SHIFT_X must be finite.')
if scenario in ('walking2', 'talking'):
    import rclpy
    from social_rl.gazebo_world import GazeboWorld
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('social_test_route')
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        world = GazeboWorld(node, buffer)
        world.wait_for_services()
        robot_x, robot_y, robot_yaw = world.map_to_world(*robot_pose)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if scenario == 'talking':
        # A 6 m world-frame segment ahead of the robot puts the pair's centre
        # 2.7-4.8 m ahead. Fixed seed repeats the existing face-to-face layout.
        end_x = robot_x + 6.0 * math.cos(robot_yaw)
        end_y = robot_y + 6.0 * math.sin(robot_yaw)
        command = (f'talking 42 route {robot_x} {robot_y} '
                   f'{end_x} {end_y} offset 0 0')
        print(json.dumps({'data': command}))
        sys.exit(0)
    # World metres: keep both endpoints in front of the reset robot, on its
    # heading. B is 2.0 m ahead; keep A at its existing 7.2 m distance.
    near_distance = 2.0
    far_distance = 1.5 + math.hypot(values[2] - values[0], values[3] - values[1]) - 0.5
    values[:4] = [
        robot_x + far_distance * math.cos(robot_yaw),
        robot_y + far_distance * math.sin(robot_yaw),
        robot_x + near_distance * math.cos(robot_yaw),
        robot_y + near_distance * math.sin(robot_yaw),
    ]
else:
    # World metres: preserve walking1's existing shifted crossing lane.
    values[0] += shift_x
    values[2] += shift_x
# Scale each leg's speed in m/s once, relative to the command's input speeds.
values[4:] = [speed * 0.85 for speed in values[4:]]
distance = math.hypot(values[2] - values[0], values[3] - values[1])
if not math.isfinite(distance) or distance <= 1e-6 or min(values[4:]) <= 0:
    sys.exit('A/B must be distinct and all four speeds must be positive.')
print(json.dumps({'data': 'walking_cycle ' + ' '.join(map(str, values))}))
PY
)"

# Publish once: Gazebo owns the loop after this command exits. Bound discovery
# so a stopped simulation or an old plugin does not leave this terminal hanging.
timeout 15s ros2 topic pub --once --wait-matching-subscriptions 1 \
    /animated_people/scenario std_msgs/msg/String "$MESSAGE"
fi
