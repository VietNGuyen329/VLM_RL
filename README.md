# VLM + RL Social Navigation (`vlm_rl_group`)

## 1. Clone & Build Workspace
```bash
git clone https://github.com/hwngo/vlm-social-nav.git ~/vlm_rl_group
cd ~/vlm_rl_group
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to social_rl social_navigation
source install/setup.bash
```

## 2. Tải Model (Hugging Face)
```bash
cd ~/vlm_rl_group
hf download hwngo/vlmrl-v1-4bit --local-dir artifacts/vlm/vlmrl-v1-4bit-91.43%-nb
hf download hwngo/vlmdwa-v1-4bit --local-dir artifacts/vlm/vlmdwa-v1-4bit-70.84%
hf download hwngo/yolo26n-pose-openvino --local-dir artifacts/yolo/yolo26n-pose_openvino_model
```
*(Chưa có Policy RL).*

## 3. Quy trình Git nhóm (Cấm push thẳng `main`)
```bash
# Tạo nhánh cá nhân (làm 1 lần đầu)
git checkout -b feat/ten-ban

# Lưu & đẩy code lên nhánh riêng
git add . && git commit -m "mo ta thay doi" && git push -u origin feat/ten-ban

# Cập nhật code mới nhất từ main về nhánh mình
git fetch origin && git merge origin/main
```

## 4. Chạy Mô phỏng (Gazebo)
Mở 4 terminal (đã `source /opt/ros/humble/setup.bash && source ~/vlm_rl_group/install/setup.bash`):
```bash
# Gazebo
ros2 launch linorobot2_gazebo gazebo.launch.py gui:=false run_ekf:=true

# Perception + VLM
ros2 launch social_navigation social_bringup.launch.py sim:=true vlm_interaction:=true yolo_model_path:=$HOME/vlm_rl_group/artifacts/yolo/yolo26n-pose_openvino_model

# Spawn người (talking / waiting / walking)
ros2 launch social_navigation social_sim.launch.py scenario:=talking

# RL Agent + RViz (gửi goal tới /rl_goal_pose)
ros2 launch social_rl rl_agent.launch.py model_path:=$HOME/vlm_rl_group/final_model.zip sim:=true localization:=true rviz:=true people:=perception
```
## 5. Train RL
```bash
ros2 launch social_rl rl_train.launch.py
```

## 6. Robot Raspberry Pi 5 8GB + laptop AI

Chuẩn bị một lần theo [hướng dẫn triển khai](docs/DEPLOY_RASPBERRY_PI5.md):
build/load image trên Pi, đặt cổng USB, build workspace và đặt model trên laptop.
Sau đó mỗi máy chạy một lệnh riêng:

```bash
# Trên Pi: cảm biến, TF/EKF, server camera và micro-ROS nhận /cmd_vel.
bash scripts/run_robot_server.sh start

# Trên laptop: thay IP bằng IP thật của Pi; model cần env_config.yaml bên cạnh.
bash scripts/run_laptop_ai.sh vlmrl 192.168.1.50 --model-path /path/to/final_model.zip
# Hoặc VLM-DWA:
bash scripts/run_laptop_ai.sh vlmdwa 192.168.1.50
# Chỉ nhận camera, chưa bật AI/điều khiển:
bash scripts/run_laptop_ai.sh receive 192.168.1.50
```

`Ctrl+C` dừng pipeline laptop. Dừng server Pi bằng
`bash scripts/run_robot_server.sh stop`.

### Chạy trực tiếp khi mọi thiết bị USB cắm vào cùng máy (luồng cũ)

Các lệnh dưới đây dùng cho chạy cục bộ hoặc khởi động từng node thủ công.
Không chạy `run_social_real.sh` đồng thời với server Pi/laptop ở trên.
```bash
# Toàn bộ pipeline: chọn vlmrl hoặc vlmdwa
bash scripts/run_social_real.sh vlmrl
bash scripts/run_social_real.sh vlmdwa

# Reset sau khi đặt robot thật về gốc (tự nhận pipeline)
bash scripts/real_reset_social.sh

# Hoặc khởi động riêng micro-ROS + LiDAR + camera
ros2 launch linorobot2_bringup bringup.launch.py \
  base_serial_port:=/dev/ttyUSB1 lidar_serial_port:=/dev/ttyUSB0

# stream camera
ifconfig
ros2 launch social_camera_zmq zmq_camera_sender.launch.py \
  config_file:=$(ros2 pkg prefix social_camera_zmq)/share/social_camera_zmq/config/pi_realsense_d435i.yaml

# receiver camera
PI_IP=192.168.1.10
ros2 run social_camera_zmq zmq_camera_receiver.py --ros-args \
  --params-file "$(ros2 pkg prefix social_camera_zmq)/share/social_camera_zmq/config/laptop_rgbd.yaml"

# YOLO
ros2 run social_perception social_vlm_perception.py

# VLM
ros2 run social_perception social_vlm_interaction.py --ros-args \
  -p vlm_profile:=vlmrl

ros2 run social_perception social_vlm_interaction.py --ros-args \
  -p vlm_profile:=vlmdwa

# RL
ros2 launch social_rl rl_agent.launch.py \
  model_path:=$HOME/vlm_rl_group/artifacts/rl/vlm_rl_walking/final_model.zip

# DWB
ros2 launch linorobot2_navigation vlm_dwa_baseline.launch.py
```
