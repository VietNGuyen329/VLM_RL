# Lệnh chạy robot và laptop

## Trên robot Intel NUC

```bash
cd ~/robot-host
bash scripts/run_robot_server.sh start
```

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

Lệnh laptop tự warm-up và in `OK`/lỗi cho từng mục. Khi hiện `SUCCESS` màu
xanh lá, nhấn **Enter** để tiếp tục; với RL/DWA, controller chỉ được bật sau
Enter. Dữ liệu vẫn được kiểm tra trong lúc chờ; `Ctrl+C` hủy. Thời gian chờ
mỗi bước mặc định 600 giây (`STARTUP_TIMEOUT_SECONDS`).

Chỉ nhận camera từ robot:

```bash
bash scripts/run_laptop_ai.sh receive IP_CUA_NUC
```

Nhận camera và chạy YOLO/tracking:

```bash
bash scripts/run_laptop_ai.sh perception IP_CUA_NUC \
  --yolo-model /path/to/yolo_model
```

Chạy VLM-RL:

```bash
bash scripts/run_laptop_ai.sh vlmrl IP_CUA_NUC \
  --yolo-model /path/to/yolo_model \
  --vlm-model /path/to/vlmrl_model \
  --model-path /path/to/final_model.zip
```

Hoặc chạy VLM-DWA (VLM riêng): 

```bash
bash scripts/run_laptop_ai.sh vlmdwa IP_CUA_NUC \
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
