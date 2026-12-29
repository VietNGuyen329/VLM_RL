# Hướng dẫn deploy host robot lên Intel NUC

NUC dùng Ubuntu 24.04, cần có Docker Engine và Docker Compose.
Cắm MCU, LiDAR và RealSense vào NUC. MCU cần có firmware micro-ROS phù hợp.

## 1. Chép gói Docker sang NUC

Nếu chép qua mạng, NUC cần bật SSH và hai máy cùng mạng.
Trên NUC, lấy tên tài khoản và IP:

```bash
whoami
hostname -I
```

Trên laptop, mở terminal tại thư mục repo `VLM_RL`, chạy:

```bash
scp log/robot-nuc-bundle.tar.gz TEN_TAI_KHOAN@IP_CUA_NUC:~/
```

Thay `TEN_TAI_KHOAN` bằng kết quả `whoami` trên NUC và `IP_CUA_NUC` bằng IP
NUC cùng mạng laptop. Ví dụ tài khoản `robot`, IP `192.168.1.50`:

```bash
scp log/robot-nuc-bundle.tar.gz robot@192.168.1.50:~/
```

Nhập mật khẩu tài khoản NUC nếu được yêu cầu. File sẽ nằm trong thư mục home
của tài khoản đó trên NUC. Nếu dùng USB, chép file vào thư mục home này.
Sau khi chép xong, thực hiện mục 2 trên NUC.

## 2. Giải nén và load image trên NUC

```bash
mkdir -p ~/robot-host
tar -xzf ~/robot-nuc-bundle.tar.gz -C ~/robot-host
cd ~/robot-host

docker load -i robot-images.tar
cp docker/.env.robot.example docker/.env.robot
```

Tài khoản chạy lệnh cần có quyền sử dụng Docker.

## 3. Đặt đúng cổng MCU và LiDAR

Trên NUC, kiểm tra các cổng USB serial:

```bash
ls -l /dev/ttyUSB* /dev/ttyACM*
```

Nếu MCU là `/dev/ttyUSB1` và LiDAR là `/dev/ttyUSB0`, mở file cấu hình:

```bash
cd ~/robot-host
nano docker/.env.robot
```

Sửa hai dòng sau:

```dotenv
BASE_SERIAL_PORT=/dev/ttyUSB1
LIDAR_SERIAL_PORT=/dev/ttyUSB0
```

Nhấn **Ctrl+O**, **Enter** để lưu, rồi **Ctrl+X** để thoát.

USB1/USB0 ở trên là cấu hình mẫu. Nếu cổng thực tế khác, thay cho đúng MCU
và LiDAR. Số cổng có thể đổi sau khi cắm lại hoặc khởi động lại NUC.

## 4. Bật host robot

Tại thư mục `~/robot-host` trên NUC:

```bash
bash scripts/run_robot_server.sh start
```

Kiểm tra trạng thái và log:

```bash
bash scripts/run_robot_server.sh status
bash scripts/run_robot_server.sh logs
```

Cần xác nhận MCU kết nối, LiDAR và camera có dữ liệu.
Ba container chạy chưa đủ chứng minh phần cứng hoạt động.

## 5. Thử nhận dữ liệu trên laptop

Cho laptop và NUC vào cùng mạng, đồng bộ giờ hai máy.
Lấy IP NUC bằng lệnh sau trên NUC:

```bash
hostname -I
```

Trên laptop, tại thư mục repo, thay `IP_CUA_NUC` bằng IP thật:

```bash
bash scripts/run_laptop_ai.sh receive IP_CUA_NUC
```

Sau khi nhận ảnh ổn, thử chế độ `perception`, kiểm tra TF và vị trí người,
rồi mới chạy `vlmrl` hoặc `vlmdwa` theo
[RUN_ROBOT_AND_LAPTOP.md](RUN_ROBOT_AND_LAPTOP.md).

Trước khi cho robot di chuyển, xác minh firmware dừng động cơ khi mất
lệnh `/cmd_vel`. Hiện vẫn cần kiểm thử NUC, cảm biến và mạng thực tế.
