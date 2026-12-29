#!/usr/bin/env bash
# Entrypoint for the robot-host Docker image.
# Modes:
#   base   - Robot URDF/TF, camera optical TF, EKF (/odom), and LiDAR (/scan).
#            Never publishes /cmd_vel; micro-ROS Agent runs in its own container.
#   camera - Isolated RGB-D (RealSense D435i) or USB webcam capture -> ZeroMQ PUB.
#   <cmd>  - Execute an arbitrary command inside the sourced ROS environment.
set -Eeuo pipefail

set +u
source /opt/ros/humble/setup.bash
source /robot_ws/install/setup.bash
set -u

declare -a child_pids=()

cleanup() {
    trap - EXIT
    trap '' INT TERM
    local pid
    for pid in "${child_pids[@]}"; do
        kill -INT -- "-$pid" 2>/dev/null || true
    done
    sleep 1
    for pid in "${child_pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -TERM -- "-$pid" 2>/dev/null || true
        fi
    done
    sleep 2
    for pid in "${child_pids[@]}"; do
        kill -KILL -- "-$pid" 2>/dev/null || true
        wait "$pid" 2>/dev/null || true
    done
}

start_bg() {
    setsid "$@" &
    child_pids+=("$!")
}

wait_any_exit() {
    local status=0
    wait -n || status=$?
    cleanup
    exit "$status"
}

mode="${1:-base}"
case "$mode" in
    base)
        trap cleanup EXIT
        trap 'exit 130' INT
        trap 'exit 143' TERM

        robot_base="${LINOROBOT2_BASE:-2wd}"
        laser_sensor="${LINOROBOT2_LASER_SENSOR-ld19}"
        if [[ "$laser_sensor" == "none" ]]; then
            laser_sensor=""
        fi
        lidar_port="${LIDAR_SERIAL_PORT:-/dev/ttyUSB0}"
        odom_topic="${ODOM_TOPIC:-/odom}"
        madgwick="${MADGWICK:-false}"

        ekf_config="$(ros2 pkg prefix linorobot2_base)/share/linorobot2_base/config/ekf.yaml"

        echo "[robot_base] base=${robot_base} laser=${laser_sensor:-none} lidar_port=${lidar_port} domain=${ROS_DOMAIN_ID:-0}"

        # 1. Robot URDF and static sensor links (base_footprint -> base_link -> laser, camera_link, ...)
        start_bg ros2 launch linorobot2_description description.launch.py rviz:=false

        # 2. Match linorobot2_bringup world -> map static frame
        start_bg ros2 run tf2_ros static_transform_publisher \
            --x "${OFFSET_X:-0.0}" \
            --y "${OFFSET_Y:-0.0}" \
            --z 0.0 \
            --roll 0.0 \
            --pitch 0.0 \
            --yaw "${OFFSET_YAW:-0.0}" \
            --frame-id world \
            --child-frame-id map

        # 3. Publish camera_link -> camera_color_optical_frame on the shared ROS domain.
        # Because robot_camera runs in an isolated local domain so raw images never
        # flood Wi-Fi DDS, this static TF keeps odom -> camera_color_optical_frame
        # intact for 3-D person localization on the laptop.
        start_bg ros2 run tf2_ros static_transform_publisher \
            --x "${CAMERA_COLOR_OFFSET_X:-0.0}" \
            --y "${CAMERA_COLOR_OFFSET_Y:-0.015}" \
            --z "${CAMERA_COLOR_OFFSET_Z:-0.0}" \
            --roll "${CAMERA_COLOR_OPTICAL_ROLL:--1.57079632679}" \
            --pitch "${CAMERA_COLOR_OPTICAL_PITCH:-0.0}" \
            --yaw "${CAMERA_COLOR_OPTICAL_YAW:--1.57079632679}" \
            --frame-id camera_link \
            --child-frame-id camera_color_optical_frame

        # 4. Optional Madgwick IMU orientation filter
        if [[ "$madgwick" == "true" ]]; then
            start_bg ros2 run imu_filter_madgwick imu_filter_madgwick_node \
                --ros-args \
                -p orientation_stddev:="${ORIENTATION_STDDEV:-0.003162278}" \
                -p publish_tf:=false
        fi

        # 5. EKF odometry fusion (/odom/unfiltered + /imu/data -> /odom + odom->base_footprint TF)
        start_bg ros2 run robot_localization ekf_node \
            --ros-args \
            --params-file "$ekf_config" \
            -r "odometry/filtered:=${odom_topic}"

        # 6. LiDAR driver (/scan)
        if [[ -n "$laser_sensor" ]]; then
            start_bg ros2 launch linorobot2_bringup lasers.launch.py \
                "sensor:=${laser_sensor}" \
                "lidar_serial_port:=${lidar_port}"
        fi

        wait_any_exit
        ;;

    camera)
        trap cleanup EXIT
        trap 'exit 130' INT
        trap 'exit 143' TERM

        camera_mode="${CAMERA_MODE:-realsense}"
        zmq_port="${ZMQ_CAMERA_PORT:-5555}"
        zmq_config_dir="$(ros2 pkg prefix social_camera_zmq)/share/social_camera_zmq/config"

        echo "[robot_camera] mode=${camera_mode} zmq=tcp://0.0.0.0:${zmq_port} internal_domain=${ROS_DOMAIN_ID:-99} localhost_only=${ROS_LOCALHOST_ONLY:-1}"

        case "$camera_mode" in
            realsense)
                start_bg ros2 launch realsense2_camera rs_launch.py \
                    camera_name:=camera \
                    camera_namespace:=/ \
                    align_depth.enable:=true \
                    enable_sync:=true \
                    enable_color:=true \
                    enable_depth:=true \
                    "rgb_camera.color_profile:=${REALSENSE_COLOR_PROFILE:-424x240x15}" \
                    "depth_module.depth_profile:=${REALSENSE_DEPTH_PROFILE:-480x270x15}"

                start_bg ros2 run social_camera_zmq zmq_camera_sender.py \
                    --ros-args \
                    --params-file "${zmq_config_dir}/pi_realsense_d435i.yaml" \
                    -p "bind_endpoint:=tcp://0.0.0.0:${zmq_port}" \
                    -p "jpeg_quality:=${ZMQ_JPEG_QUALITY:-65}"
                wait_any_exit
                ;;

            webcam)
                start_bg ros2 run social_camera_zmq zmq_camera_sender.py \
                    --ros-args \
                    --params-file "${zmq_config_dir}/pi_webcam.yaml" \
                    -p "device:=${WEBCAM_DEVICE:-/dev/video0}" \
                    -p "bind_endpoint:=tcp://0.0.0.0:${zmq_port}" \
                    -p "jpeg_quality:=${ZMQ_JPEG_QUALITY:-80}"
                wait_any_exit
                ;;

            none)
                echo "[robot_camera] CAMERA_MODE=none; camera streaming disabled."
                exit 0
                ;;

            *)
                echo "[robot_camera] Unsupported CAMERA_MODE=${camera_mode} (expected: realsense, webcam, none)" >&2
                exit 2
                ;;
        esac
        ;;

    *)
        exec "$@"
        ;;
esac
