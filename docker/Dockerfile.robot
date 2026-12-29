# ARM64 ROS 2 Humble image for Raspberry Pi 5 8GB (Ubuntu 24.04 host).
# Runs ONLY hardware drivers, EKF, TF, and ZeroMQ camera streaming.
# All AI workloads (YOLO, VLM, RL/Nav2) run on the remote laptop.
FROM ros:humble-ros-base

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV PYTHONUNBUFFERED=1

RUN test "$(dpkg --print-architecture)" = arm64 \
    && apt-get -o Acquire::Retries=3 -o Acquire::http::Timeout=30 update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        python3-colcon-common-extensions \
        python3-numpy \
        python3-opencv \
        python3-yaml \
        python3-zmq \
        ros-humble-cv-bridge \
        ros-humble-image-transport \
        ros-humble-imu-filter-madgwick \
        ros-humble-joint-state-publisher \
        ros-humble-realsense2-camera \
        ros-humble-rmw-cyclonedds-cpp \
        ros-humble-rmw-fastrtps-cpp \
        ros-humble-robot-localization \
        ros-humble-robot-state-publisher \
        ros-humble-tf2-ros \
        ros-humble-tf2-tools \
        ros-humble-urdf \
        ros-humble-xacro \
        util-linux \
        usbutils \
        v4l-utils

WORKDIR /robot_ws

# Copy only the robot-side packages (no Gazebo, Nav2, YOLO, VLM, RL, or micro-ROS superbuild).
COPY linorobot2_base/ /robot_ws/src/linorobot2_base/
COPY linorobot2_description/ /robot_ws/src/linorobot2_description/
COPY linorobot2_bringup/ /robot_ws/src/linorobot2_bringup/
COPY ldlidar_stl_ros2/ /robot_ws/src/ldlidar_stl_ros2/
COPY social_camera_zmq/ /robot_ws/src/social_camera_zmq/

RUN source /opt/ros/humble/setup.bash \
    && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --executor sequential \
        --merge-install \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

COPY docker/.fastrtps.xml /etc/ros/fastrtps_udp.xml
COPY docker/robot-entrypoint.sh /usr/local/bin/robot-entrypoint.sh
RUN chmod +x /usr/local/bin/robot-entrypoint.sh

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/etc/ros/fastrtps_udp.xml

ENTRYPOINT ["/usr/local/bin/robot-entrypoint.sh"]
CMD ["base"]
