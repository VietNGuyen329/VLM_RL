# Lệnh chạy robot và laptop

## Trên robot Raspberry Pi 5

```bash
cd ~/robot-host
bash scripts/run_robot_server.sh start
```

Lệnh tự kiểm tra micro-ROS/MCU, odom, IMU, LiDAR/TF và camera/ZeroMQ.
`OK` màu xanh; `WAIT` màu vàng khi đang chờ; `FAIL` màu đỏ kèm nguyên nhân
và log container khi kiểm tra thất bại. Chỉ hiện **`SERVER READY` màu xanh**
sau khi các mục đạt liên tục 2 giây. Sau đó chạy lệnh laptop bên dưới.
Mặc định chờ tối đa 120 giây; khi lỗi, container vẫn chạy để xem log.

Xem trạng thái và log:

```bash
bash scripts/run_robot_server.sh status
bash scripts/run_robot_server.sh logs
```

Dừng robot host:

```bash
bash scripts/run_robot_server.sh stop
```

## Trên laptop

Mở terminal tại thư mục repo. Thay IP và đường dẫn model bằng giá trị
thực tế. Chọn một chế độ dưới đây; nhấn `Ctrl+C` để dừng trước khi đổi chế độ.

Lệnh laptop tự warm-up và in `OK`/lỗi cho từng mục (ngưỡng độ tươi khớp với
RL: `0.5 s` cho `/scan`, `/odom`, `/imu`; `1.0 s` cho camera và tracking). Khi
toàn bộ mục giữ `OK` liên tục **2.0 giây**, hệ thống hiện `SUCCESS` màu xanh lá
và **tự động bật controller** — robot vẫn đứng yên chờ bạn đặt **2D Pose
Estimate** và chọn **2D Goal Pose** trên RViz (`Ctrl+C` hủy bất cứ lúc nào).
Nếu muốn dừng chờ bấm **Enter** thủ công trước khi bật controller (ví dụ lần
đầu chạy thử trên sàn), đặt `WARMUP_REQUIRE_ENTER=1`. Thời gian chờ tổng mỗi
bước mặc định 600 giây (`STARTUP_TIMEOUT_SECONDS`).

Chỉ nhận camera từ robot:

```bash
bash scripts/run_laptop_ai.sh receive IP_CUA_PI
```

Nhận camera và chạy YOLO/tracking:

```bash
bash scripts/run_laptop_ai.sh perception IP_CUA_PI \
  --yolo-model /path/to/yolo_model
```

Chạy VLM-RL:

```bash
bash scripts/run_laptop_ai.sh vlmrl IP_CUA_PI \
  --yolo-model /path/to/yolo_model \
  --vlm-model /path/to/vlmrl_model \
  --model-path /path/to/final_model.zip
```

Hoặc chạy VLM-DWA (VLM riêng): 

```bash
bash scripts/run_laptop_ai.sh vlmdwa IP_CUA_PI \
  --yolo-model /path/to/yolo_model \
  --vlm-model /path/to/vlmdwa_model
```

Chạy RL riêng trên laptop:

```bash
bash scripts/run_rl_real.sh /path/to/final_model.zip
```

Thay đường dẫn model thật; `env_config.yaml` nằm cạnh file `.zip`.
Dùng khi robot host, receiver, YOLO và VLM đã chạy riêng.
Trong RViz, đặt **2D Pose Estimate** rồi chọn **2D Goal Pose**; `Ctrl+C` để dừng.
Chọn lệnh này hoặc pipeline `vlmrl` đầy đủ ở trên, tránh bật hai RL cùng lúc.
