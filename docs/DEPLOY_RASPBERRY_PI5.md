# Deploy host robot lên Raspberry Pi 5 8GB

Pi dùng **Ubuntu 24.04 64-bit**, Docker Engine và Docker Compose.
Container robot dùng ROS 2 Humble trên Ubuntu 22.04 **ARM64**.
Pi chỉ chạy cảm biến và nhận lệnh; AI vẫn chạy trên laptop.

Gói NUC cũ `robot-nuc-bundle.tar.gz` là amd64, không dùng cho Pi.
Cần build image ARM64 theo các bước dưới đây. Máy build cần có Internet;
sau khi build/load image xong, lệnh bật host không tải thêm gì.

## 1. Chép mã nguồn cần build sang Pi

Trên Pi, lấy tài khoản và IP:

```bash
whoami
hostname -I
```

Trên laptop, tại thư mục repo, tạo gói mã nguồn. Gói này chỉ gồm các thư mục
cần cho host robot, không gồm model AI hoặc thư mục build/install:

```bash
tar -czf /tmp/robot-pi5-source.tar.gz \
  docker scripts docs linorobot2_base linorobot2_description \
  linorobot2_bringup ldlidar_stl_ros2 social_camera_zmq

scp /tmp/robot-pi5-source.tar.gz TEN_TAI_KHOAN@IP_CUA_PI:~/
```

Thay `TEN_TAI_KHOAN` và `IP_CUA_PI` bằng thông tin vừa lấy. Pi cần bật SSH
nếu dùng SCP. Có thể chép file qua USB vào thư mục home của Pi.

## 2. Chuẩn bị và điền cổng USB trên Pi

Pi cần có Docker Engine và Compose plugin. Nếu chưa cài, xem
[hướng dẫn Docker cho Ubuntu](https://docs.docker.com/engine/install/ubuntu/).
Các lệnh Docker cần tài khoản có quyền dùng Docker daemon.

Trên Pi:

```bash
uname -m
dpkg --print-architecture
docker version
docker compose version
```

Kiến trúc mong đợi lần lượt là `aarch64` và `arm64`.
Giải nén mã nguồn vào thư mục triển khai mới:

```bash
mkdir -p ~/robot-host
tar -xzf ~/robot-pi5-source.tar.gz -C ~/robot-host
cd ~/robot-host
cp -n docker/.env.robot.example docker/.env.robot
```

Cắm MCU, LiDAR và RealSense vào Pi. MCU cần có firmware micro-ROS phù hợp.
Kiểm tra cổng rồi mở cấu hình:

```bash
ls -l /dev/ttyUSB* /dev/ttyACM*
nano docker/.env.robot
```

Nếu MCU là USB1 và LiDAR là USB0, sửa hai dòng:

```dotenv
BASE_SERIAL_PORT=/dev/ttyUSB1
LIDAR_SERIAL_PORT=/dev/ttyUSB0
```

Đây là cổng mẫu; thay theo thiết bị thật. Số cổng có thể đổi sau khi cắm lại.
Giữ `CAMERA_MODE=realsense` và `ROS_DOMAIN_ID=0` nếu dùng cấu hình mặc định.
Trong nano: **Ctrl+O**, **Enter** để lưu, **Ctrl+X** để thoát.

RealSense dùng cổng USB 3 của Pi. Khả năng camera hoạt động còn phụ thuộc
nguồn, USB và kernel Pi; Docker không thay kernel của máy chủ.

## 3. Build image ARM64 trực tiếp trên Pi một lần

Tại `~/robot-host` trên Pi:

```bash
bash scripts/run_robot_server.sh build
```

Lệnh build image `vlm-social-nav-robot:pi5` và tải micro-ROS Agent ARM64.
Build C++ giới hạn hai luồng, các package build lần lượt để giảm RAM dùng.
Không chạy lệnh build này trên laptop amd64 nếu chưa có builder hỗ trợ ARM64.

Kiểm tra hai image sau khi build thành công:

```bash
docker image inspect vlm-social-nav-robot:pi5 --format '{{.Architecture}}'
docker image inspect microros/micro-ros-agent:humble --format '{{.Architecture}}'
```

Cả hai cần hiện `arm64`.

## 4. Bật host robot

Trên Pi:

```bash
cd ~/robot-host
bash scripts/run_robot_server.sh start
```

Xem trạng thái và log:

```bash
bash scripts/run_robot_server.sh status
bash scripts/run_robot_server.sh logs
```

Lệnh `start` tự kiểm tra dữ liệu MCU/IMU, subscriber `/cmd_vel`, odom EKF,
LiDAR/TF và ảnh RGB-D/CameraInfo thực tế qua ZeroMQ. Không phát lệnh di chuyển.
Terminal hiện `OK` xanh, `WAIT` vàng; nếu không đạt trong 120 giây hoặc
container dừng/restart, hiện `FAIL` đỏ với nguyên nhân và log container.
Chỉ khi dữ liệu đạt liên tục 2 giây mới hiện **`SERVER READY` xanh**.
Lỗi kiểm tra không tắt container; sửa lỗi rồi chạy lại `start`.
Nếu camera là webcam, chỉ kiểm tra RGB và ghi rõ không đủ RGB-D cho VLM-RL;
nếu tắt LiDAR, mục đó hiện `SKIP`, không chứng nhận LiDAR hoạt động.
Có thể tăng thời gian chờ bằng `SERVER_STARTUP_TIMEOUT_SECONDS=180 bash scripts/run_robot_server.sh start`.
Kiểm tra dùng Python 3 trên Pi và các thư viện đã có trong container;
cần chép kèm hai file `scripts/robot_server_check.py` và `scripts/robot_server_probe.py`.
Những lần sau chỉ cần lệnh `start`, không build lại.

Dừng host:

```bash
bash scripts/run_robot_server.sh stop
```

## 5. Chạy trên laptop

Cho laptop và Pi cùng mạng và đồng bộ giờ. Tại thư mục repo trên laptop,
thay `IP_CUA_PI` bằng IP thật:

```bash
bash scripts/run_laptop_ai.sh receive IP_CUA_PI
```

Các lệnh `perception`, `vlmrl`, `vlmdwa` và RL riêng nằm trong
[RUN_ROBOT_AND_LAPTOP.md](RUN_ROBOT_AND_LAPTOP.md).
Warm-up trên laptop vẫn kiểm tra dữ liệu trước khi cho chạy.
Trước khi di chuyển, xác minh firmware dừng động cơ khi mất `/cmd_vel`.

## 6. Tạo gói offline sau khi đã build ARM64

Nếu cần mang image sang Pi khác hoặc lưu lại để cài sau, tại thư mục repo
đã có hai image ARM64 (ví dụ ngay trên Pi vừa build), chạy:

```bash
python3 scripts/package_robot_server.py log/robot-pi5-bundle.tar.gz
```

Script chỉ nhận image ARM64. File output phải chưa tồn tại.
Chép gói sang home của Pi đích, rồi chạy trên Pi đó:

```bash
mkdir -p ~/robot-host
tar -xzf ~/robot-pi5-bundle.tar.gz -C ~/robot-host
cd ~/robot-host
docker load -i robot-images.tar
cp -n docker/.env.robot.example docker/.env.robot
nano docker/.env.robot
bash scripts/run_robot_server.sh start
```

Gói offline chỉ có sau khi build ARM64 và đóng gói thành công. Gói NUC đã
build trước đây không được đổi tên rồi dùng thay gói Pi.
