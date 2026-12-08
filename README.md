# HRI final – Context-Adaptive Human Approaching and Yielding on TurtleBot 4

**Điều hướng tiếp cận và nhường đường thích nghi theo ngữ cảnh cho tương tác người – robot trên TurtleBot 4.**

TurtleBot 4 đi giao hàng trong phòng lab. Trên đường đi, robot phát hiện người (LiDAR + camera OAK-D), theo dõi vị trí
và vận tốc của từng người, dự đoán xung đột và quyết định cách cư xử:

- **Hành lang hẹp:** không đủ chỗ cho cả hai → robot **nhường đường**: lùi vào chỗ trống cạnh cửa hành lang đứng chờ,
  người đi qua rồi mới đi tiếp (thay vì đối mặt nhau giữa hành lang như Nav2 thường).
- **Hành lang rộng:** đủ chỗ → robot **lệch làn** đi vòng qua người, không dừng.
- Người quá gần → giảm tốc / dừng an toàn.

Kèm theo: Behavior Manager (FSM có nhớ nhiệm vụ dang dở), tìm kiện hàng bằng ArUco, Web App, lệnh giọng nói và cử chỉ.

Nền tảng: Ubuntu 22.04, ROS 2 Humble, Nav2, Gazebo Ignition Fortress, TurtleBot 4 Standard (Create 3, RPLIDAR A1, OAK-D Pro).

---

## Mục lục

1. [Trạng thái](#1-trạng-thái)
2. [Kiến trúc](#2-kiến-trúc)
3. [Cấu trúc thư mục](#3-cấu-trúc-thư-mục)
4. [Cài đặt và build](#4-cài-đặt-và-build)
5. [Chạy trên mô phỏng](#5-chạy-trên-mô-phỏng)
6. [Thử nghiệm trên mô phỏng](#6-thử-nghiệm-trên-mô-phỏng)
7. [Chạy trên TurtleBot 4 thật](#7-chạy-trên-turtlebot-4-thật)
8. [Thử nghiệm trên robot thật](#8-thử-nghiệm-trên-robot-thật)
9. [Sự cố đã biết trên robot thật](#9-sự-cố-đã-biết-trên-robot-thật)
10. [Tài liệu chi tiết](#10-tài-liệu-chi-tiết)

---

## 1. Trạng thái

| Phần | Mô phỏng | Robot thật |
|---|---|---|
| Phát hiện người bằng LiDAR, tracker (vị trí, vận tốc) | ✅ recall 82–96 %, RMSE 0.06–0.09 m | 🟡 chạy được, chưa đo sai số |
| Phát hiện người bằng camera OAK-D (MobileNet-SSD) + ghép LiDAR | — | 🟡 detect chạy (score 0.95–1.0); ghép LiDAR mới thử offline |
| Quyết định nhường đường / lệch làn (`yield_decision`) | ✅ | ⬜ chưa chạy lượt có người |
| Behavior Manager (FSM + task memory) | ✅ hẹp 3/3, rộng 7/8 lượt | ⬜ |
| ArUco tìm kiện, Web App, giọng nói, cử chỉ | ✅ code / sim | ⬜ chưa thử phần cứng |
| Bản đồ lab thật, localization, Nav2 | — | ✅ `maps/real_lab2`, tọa độ thử nghiệm đã đo |
| Unit test (không cần ROS) | ✅ 90/90 | |

Chi tiết từng hạng mục và việc còn lại: [`docs/Viec_con_lai.md`](docs/Viec_con_lai.md).

---

## 2. Kiến trúc

```
 CẢM BIẾN (robot)                 NHẬN BIẾT NGƯỜI (laptop)                       QUYẾT ĐỊNH (laptop)          THỰC THI
 OAK-D ảnh màu (nén) ─► rgb_person_detector ─► oakd_human_detector ─┐
                        (MobileNet-SSD)          (hướng từ ảnh,     │
                                                  khoảng cách /scan)├─► human_tracker ─► yield_decision ─┬─► /hri/yield_decision
 LiDAR /scan ─────────► lidar_human_detector ───────────────────────┘    /hri/humans       (dự đoán,     ├─► /hri/yield_wait_pose
                                                                                            xung đột,     ├─► /hri/avoid_path
                                                                                            chính sách)   └─► /speed_limit ─► Nav2
 Lệnh người dùng (web / giọng nói / cử chỉ) ─► /hri/command ─► behavior_manager (FSM) ─► Nav2 NavigateThroughPoses
 Camera ─► aruco_detector ─► /hri/package                        ▲ (thử nghiệm: yield_test_driver thay FSM)
```

- Thuật toán nằm trong `hri_perception/core/` (thuần Python, không phụ thuộc ROS, có unit test); các node ROS chỉ là lớp vỏ.
- Message chung của nhóm: gói `hri_msgs` (`HumanDetection(Array)`, `TrackedHuman(Array)`, `YieldDecision`, `HriCommand`, `PackageDetection`).
- Chi tiết vòng lặp 10 Hz, ánh xạ trạng thái FSM ↔ quyết định ↔ hành động: [`docs/Thu_nghiem_robot_that.md`](docs/Thu_nghiem_robot_that.md) mục 1, [`docs/FSM.md`](docs/FSM.md).

### Các node chính (`hri_perception`)

| Node | Vai trò |
|---|---|
| `lidar_human_detector` | Phân cụm `/scan`, tìm cụm hình chân người, loại vật cản tĩnh của bản đồ |
| `rgb_person_detector` | MobileNet-SSD (OpenCV DNN) trên ảnh nén của OAK-D, chạy trên laptop, ~20 ms/khung |
| `oakd_human_detector` | Khung người 2D → hướng (camera_info + TF) + khoảng cách (LiDAR theo hướng đó) → vị trí trên `map`. Chế độ `spatial` dùng depth của OAK-D nếu có nguồn riêng cho camera |
| `human_tracker` | Kalman + ghép cặp nhiều nguồn → `/hri/humans` (vị trí, vận tốc, độ tin cậy) |
| `yield_decision` | Dự đoán quỹ đạo, tính khe trống, chọn PROCEED / SLOW_DOWN / AVOID / YIELD / CLEAR_TO_RESUME; tìm chỗ đứng chờ và điểm lệch làn |
| `behavior_manager` | FSM điều phối nhiệm vụ, nhớ phần dang dở, gọi Nav2 / Create 3 |
| `yield_test_driver` | Driver thử nghiệm A → B, đo chỉ số, ghi CSV |
| `aruco_detector`, `web_dashboard`, `voice_command`, `gesture_command` | Tìm kiện, giao diện web (cổng 8080), lệnh giọng nói (Vosk), cử chỉ (MediaPipe) |
| `gz_human_mover`, `mock_human_publisher`, `gt_localizer`, `tracker_eval` | Công cụ mô phỏng và đánh giá |

---

## 3. Cấu trúc thư mục

```
hri_final/
  ros2_ws/src/
    hri_msgs/          message chung
    hri_perception/    node, core/ (thuật toán), launch/, config/ (perception.yaml: sim, robot.yaml: robot thật), test/
    hri_sim_tools/     clock_throttle (C++): giảm /clock cho node Python khi mô phỏng
  scripts/             01–04: mô phỏng · run_experiment.sh: thí nghiệm sim tự động
                       05–06: robot thật · real_experiment.conf: tọa độ A/B · build.sh, env.sh, robot_env.sh, ...
  sim/                 make_hri_lab.py (sinh world + bản đồ hri_lab), hri.rviz
  maps/                hri_lab (bản đồ sim) · real_lab2 (bản đồ lab thật, kèm ảnh xem trước và các điểm thử nghiệm)
  models/mobilenet_ssd MobileNet-SSD (Caffe, PASCAL VOC) cho rgb_person_detector
  markers/             marker ArUco để in
  results/             summary.csv và CSV từng lượt (sim), results/real/ (robot thật)
  docs/                hướng dẫn chi tiết (mục 10)
```

---

## 4. Cài đặt và build

**Phụ thuộc ngoài repo** (đặt cạnh thư mục `hri_final`):

| Dùng cho | Cần | Ghi chú |
|---|---|---|
| Mô phỏng | workspace mô phỏng TurtleBot 4 cha (`../scripts/env.sh`, overlay ogre2) | `scripts/env.sh` source env này (ROS_DOMAIN_ID=42) |
| Robot thật | `../turtlebot4_kit` (cấu hình kết nối robot: Discovery Server, IP, fingerprint SSH) | `scripts/robot_env.sh` dùng `turtlebot4_kit/scripts/env.sh`; đổi chỗ bằng `TB4_KIT_DIR=...` |

Gói hệ thống: ROS 2 Humble, `turtlebot4_desktop` / `turtlebot4_simulator`, `turtlebot4_navigation`, Nav2,
`python3-opencv`, `python3-scipy`, `python3-numpy`, `python3-pytest`.

```bash
cd hri_final
./scripts/build.sh                 # colcon build --symlink-install (hri_msgs, hri_perception, hri_sim_tools)

# Unit test (không cần ROS đang chạy)
cd ros2_ws/src/hri_perception && PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest -q test/
```

Lưu ý môi trường (các script đã tự xử lý):
- Anaconda bị gỡ khỏi PATH: colcon và rclpy phải dùng `/usr/bin/python3` (3.10).
- `PYTHONNOUSERSITE=1`: numpy 2.x trong `~/.local` làm hỏng `cv2` của ROS.
- Thư viện tuỳ chọn: `./scripts/setup_extras.sh --voice` (Vosk + model tiếng Việt), `--gesture` (MediaPipe) → cài vào `.pydeps/`.

---

## 5. Chạy trên mô phỏng

Mỗi terminal: `source scripts/env.sh`.

```bash
./scripts/01_sim.sh                          # Gazebo + TurtleBot 4 trong world hri_lab (--headless: không GUI)
GT_LOC=1 ./scripts/02_nav.sh                 # map_server + định vị (GT_LOC=1: ground truth; bỏ đi để dùng AMCL) + Nav2
./scripts/03_perception.sh narrow_corridor   # người trong Gazebo + perception + yielding + ArUco + web
./scripts/04_yield_test.sh narrow            # robot chạy lộ trình qua hành lang hẹp
```

- Xem trực quan: `./scripts/rviz.sh`, web `http://localhost:8080`.
- Robot do FSM điều khiển: `USE_FSM=1 ./scripts/04_yield_test.sh narrow`.
- So sánh với Nav2 thuần: `./scripts/04_yield_test.sh narrow baseline`.
- Tắt mọi tiến trình ROS/Gazebo: `./scripts/stop_all.sh`.

Kịch bản người (`03_perception.sh <tên>`, định nghĩa trong `core/scenarios.py`):

| Kịch bản | Mô tả |
|---|---|
| `narrow_corridor` | Người đi ngược chiều trong hành lang 1.0 m |
| `wide_headon` | Người đi ngược chiều giữa hành lang 2.5 m (trường hợp lệch làn) |
| `wide_corridor` | Người đi trong hành lang rộng rồi rẽ, gặp robot ở cửa hành lang |
| `crossing` | Người đi cắt ngang |
| `blocker`, `long_blocker` | Người đứng chắn hành lang 25 s / lâu |
| `direction_change`, `near_package`, `caller_only`, `full_demo` | Đổi hướng đột ngột, người gần kiện, chỉ người gọi, demo tổng hợp |

---

## 6. Thử nghiệm trên mô phỏng

`run_experiment.sh` chạy **một lượt sạch** từ đầu đến cuối (sim mới → định vị → Nav2, tự thử lại nếu bringup lỗi →
perception → driver → tắt), trong ROS domain / Gazebo partition riêng, không ảnh hưởng ROS khác trên máy.

```bash
./scripts/run_experiment.sh narrow_corridor narrow             # proposed, hành lang hẹp
./scripts/run_experiment.sh narrow_corridor narrow baseline    # Nav2 thuần
LABEL_SUFFIX=_headon ./scripts/run_experiment.sh wide_headon wide
RUNS=5 ./scripts/run_experiment.sh narrow_corridor narrow      # lặp 5 lượt
LOC=amcl ./scripts/run_experiment.sh narrow_corridor narrow    # dùng AMCL thay ground truth
USE_FSM=1 ./scripts/run_experiment.sh narrow_corridor narrow   # robot do behavior_manager điều khiển
```

Kết quả: `results/summary.csv` (mỗi lượt một dòng: thành công, thời gian, khoảng cách nhỏ nhất tới người, số lần dừng,
thời gian nhường, ...) và `results/<nhãn>_<giờ>.csv`. Log từng node ở `results/logs/` (không đưa lên git).

Kết quả chính (chi tiết và các lỗi đã sửa: [`docs/Huong_dan.md`](docs/Huong_dan.md) mục B.8):

| Cấu hình | Thành công | Thời gian | K/c nhỏ nhất tới người | Ghi chú |
|---|---|---|---|---|
| proposed – hẹp (GT × 5, AMCL × 4) | 9/9 | 61–64 s | **1.12–1.30 m** | đứng tránh sang bên chờ người đi qua |
| baseline – hẹp | kẹt 2/3 lượt | đến 180 s | 0.32–0.51 m | robot và người đối mặt giữa hành lang |
| proposed – rộng, `wide_headon` | 1/1 (cần thêm lượt) | 43.1 s | 0.72 m | lệch làn, 0 lần dừng |
| baseline – rộng | 2/2 | 43.2–43.5 s | 0.46 m | đi sát người |

---

## 7. Chạy trên TurtleBot 4 thật

Hướng dẫn đầy đủ: [`docs/Thu_nghiem_robot_that.md`](docs/Thu_nghiem_robot_that.md) (thiết kế + quy trình) và
[`docs/Huong_dan.md`](docs/Huong_dan.md) mục C.

### 7.1 Cấu hình robot đang dùng

- Không namespace: topic ở gốc (`/scan`, `/odom`, `/cmd_vel`, `/oakd/...`); Create 3 ở `/_do_not_use`,
  `create3-republisher.service` chuyển tiếp (`robot_ns:=/_do_not_use republisher_ns:=/`).
- Fast DDS Discovery Server trên robot, cổng 11811, **server ID 0** → laptop dùng `ROS_DISCOVERY_SERVER="<IP>:11811;"`
  (đã đặt trong `turtlebot4_kit/scripts/env.sh`). Mọi node, kể cả node chạy trên laptop, tìm nhau qua server này.
- Camera OAK-D để **cấu hình ảnh màu thường** (`i_nn_type: none`); nhận diện người chạy trên laptop
  (lý do: mục 9).
- Laptop phải mở tường lửa cho robot: `sudo ufw allow from <IP robot>`.

### 7.2 Các bước (mỗi terminal laptop: `source scripts/robot_env.sh <IP robot>`)

| # | Ở đâu | Lệnh | Đợi |
|---|---|---|---|
| 1 | Pi | Kiểm tra: `lsusb \| grep -iE '03e7\|10c4'`, `ros2 topic hz /odom` (~20 Hz), `ros2 topic hz /scan` (~7–8 Hz). Rời dock (nếu đang ở dock): `ros2 action send_goal /_do_not_use/undock irobot_create_msgs/action/Undock "{}"` | |
| 2 | Pi | `ros2 launch turtlebot4_navigation localization.launch.py map:=$HOME/maps/real_lab2.yaml` | `Managed nodes are active` |
| 3 | Pi | Đặt pose ở vạch A: `ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped "{header: {frame_id: map}, pose: {pose: {position: {x: -0.03, y: -0.48}, orientation: {z: 0.741, w: 0.672}}, covariance: [0.1,0,0,0,0,0, 0,0.1,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.05]}}"` (hoặc 2D Pose Estimate trong RViz) | |
| 4 | Pi | `ros2 launch turtlebot4_navigation nav2.launch.py params_file:=$HOME/nav2_light.yaml` | `Managed nodes are active` |
| 5 | Pi | `ros2 service call /oakd/start_camera std_srvs/srv/Trigger` – giữ terminal để dừng khẩn cấp: `ros2 service call /e_stop irobot_create_msgs/srv/EStop "{e_stop_on: true}"` | `success=True` |
| 6 | Laptop | `ROBOT_IP=<IP> ./scripts/05_robot_perception.sh` | `rgb_person_detector` báo ~15–30 ảnh/s |
| 7 | Laptop | `ROBOT_IP=<IP> ./scripts/06_robot_yield_test.sh narrow proposed 1` | hỏi Enter |

`nav2_light.yaml` là bản nhẹ của `nav2.yaml` gốc cho Pi (controller 10 Hz, ít mẫu quỹ đạo hơn):
```bash
cp /opt/ros/humble/share/turtlebot4_navigation/config/nav2.yaml ~/nav2_light.yaml
sed -i -E 's/^(\s*controller_frequency:).*/\1 10.0/; s/^(\s*vx_samples:).*/\1 10/; s/^(\s*vtheta_samples:).*/\1 15/; s/^(\s*expected_planner_frequency:).*/\1 2.0/' ~/nav2_light.yaml
```

Localization và Nav2 chạy trên Pi để không phụ thuộc WiFi; perception chạy trên laptop.
`05_robot_perception.sh` mặc định `oakd_nn:=laptop`; muốn dùng NN trên chip OAK-D: thêm `oakd_nn:=camera`.

### 7.3 Bản đồ và tọa độ

- Quét bản đồ **sau khi dựng hành lang** (SLAM trên Pi để tránh WiFi): `ros2 launch turtlebot4_navigation slam.launch.py`,
  lưu bằng `ros2 run nav2_map_server map_saver_cli -f ~/maps/<tên>`, rồi sửa `free_thresh: 0.196` trong file yaml.
- Lấy tọa độ: lái robot tới từng điểm và đọc `/amcl_pose` (hoặc RViz *Publish Point* → `/clicked_point`), ghi vào
  [`scripts/real_experiment.conf`](scripts/real_experiment.conf): `START_POSE` (vạch A + hướng), `WP_NARROW` (cửa hành lang → B), `WP_WIDE`.
- Hiện tại: `real_lab2` (4.6 × 7.55 m), A = (−0.03, −0.48, 1.67), cửa hành lang hẹp = (−1.35, 0.55), B = (−1.79, 3.76).
  Ảnh: `maps/real_lab2_points.png`.

### 7.4 Thử riêng phần nhận diện người

```bash
# detect trên laptop, kèm ảnh có khung
ros2 run hri_perception rgb_person_detector --ros-args --params-file ros2_ws/src/hri_perception/config/robot.yaml -p publish_debug:=true
ros2 run rqt_image_view rqt_image_view /hri/oakd/detections_2d/debug/compressed
# ghép LiDAR, in góc + khoảng cách mỗi người (map_frame:=odom: không cần localization)
ros2 run hri_perception oakd_human_detector --ros-args --params-file ros2_ws/src/hri_perception/config/robot.yaml \
  -p input_topic:=/hri/oakd/detections_2d -p "nn_input_size:=[0, 0]" -p map_frame:=odom -p debug:=true
```

---

## 8. Thử nghiệm trên robot thật

Thiết kế đầy đủ (bố trí, quy tắc cho người tham gia, phiếu ghi, phân tích): [`docs/Thu_nghiem_robot_that.md`](docs/Thu_nghiem_robot_that.md).

**Cấu hình so sánh** (`06_robot_yield_test.sh <wide|narrow> <cấu hình> [lượt]`):

| Cấu hình | Ý nghĩa |
|---|---|
| `proposed` | Nhường đường, đứng tránh sang bên (hẹp) / lệch làn (rộng) |
| `stop` | Nhường đường, đứng tại chỗ |
| `baseline` | Nav2 thuần – **perception phải chạy với `publish_speed_limit:=false`** (script tự kiểm tra) |

**Bố trí:**
- Hẹp: lối đi ~1.0 m, dài ≥ 3–4 m, vật chắn cao ≥ 30 cm (LiDAR quét ở ~20 cm); cạnh cửa hành lang phía robot có khoảng trống ~1.2 × 1.2 m làm chỗ chờ.
- Rộng: lối đi ≥ 2.0 m; người đi ngược chiều lệch tâm 0.4–0.5 m.
- Vạch T: robot chạm vạch thì người bắt đầu đi.

**Quy trình kiểm tra trước khi chạy chính thức** (đạt mới qua bước sau):

| # | Làm gì | Đạt khi |
|---|---|---|
| 1 | Hành lang trống: `ros2 topic echo /hri/humans` | Không có track giả lâu hơn 1 s |
| 2 | Người đứng ở 3 điểm đã đánh dấu | Vị trí người lệch ≤ 0.3 m |
| 3 | `06_robot_yield_test.sh narrow proposed` không có người, 2 lượt | Tới B, `stops = 0` |
| 4 | Robot đứng yên, người đi qua: `ros2 topic echo /hri/yield_decision --field decision_name` | YIELD khi người còn ~2.5 m, CLEAR_TO_RESUME sau khi đi qua |
| 5 | Lượt có người, `ros2 param set /controller_server FollowPath.max_vel_x 0.15` | Robot dừng/tránh đúng lúc, tự đi tiếp tới B |

**Chạy chính thức:** ≥ 5 lượt mỗi cấu hình mỗi trường hợp, xen kẽ theo khối (proposed/stop xen kẽ, rồi baseline).
Kết quả: `results/real/summary.csv`, CSV từng lượt; rosbag: `bags/<nhãn>_<lượt>_<giờ>/`.

---

## 9. Sự cố đã biết trên robot thật

| Triệu chứng | Nguyên nhân | Cách xử lý |
|---|---|---|
| `usb ... over-current` trong `dmesg`, camera `Device already closed`, LiDAR rớt (`cp210x disconnected`), có lúc hub USB treo (`err = -110`) | OAK-D kéo sụt đường 5 V của Pi khi bật RGBD/NN trên chip, hoặc lúc camera khởi động lại | Để camera ở ảnh thường, detect trên laptop. Hub treo: tắt hẳn nguồn robot. Lâu dài: **cấp nguồn riêng cho camera** (OAK Y-Adapter hoặc hub USB 3 có nguồn) |
| Mất `/odom`, AMCL báo `timestamp ... earlier than all the data in the transform cache` | `create3-republisher` crash khi chuyển tiếp action `/undock` | Undock/dock gọi thẳng `/_do_not_use/undock`, `/_do_not_use/dock`. Cho service tự bật lại: drop-in `Restart=always` |
| Khởi động lại dịch vụ xong LiDAR `buffer overflow`, camera `X_LINK_DEVICE_ALREADY_IN_USE` | `systemctl restart` chạy chồng hai bản launch | `stop` → kiểm tra `pgrep -af 'rplidar\|component_container\|create3_republisher'` sạch → `start` (cả `turtlebot4.service` và `create3-republisher.service`) |
| Nav2 `No valid trajectories ... Hits Obstacle`, `Control loop missed its desired rate` | Pi quá tải; vật cản sát robot; hành lang trên bản đồ quá hẹp | Dùng `nav2_light.yaml`; hành lang thật ≥ ~1 m rồi quét lại bản đồ |
| Laptop không thấy topic nào dù ping được | Tường lửa ufw; daemon ROS cũ; WiFi rớt | `sudo ufw allow from <IP>`; `--no-daemon`; dùng **mạng riêng** (router hoặc hotspot 2.4 GHz) |
| RViz trên laptop crash (exit -9 / -11) | GPU Intel + dữ liệu đến chậm qua WiFi | Đặt pose bằng `/initialpose` trên Pi; RViz chỉ để xem |

Thêm mạng hotspot cho robot (giữ WiFi cũ làm dự phòng) – kiểm tra robot thấy hotspot trước:
```bash
sudo iw dev wlan0 scan | grep -E 'SSID: |freq:' | grep -B1 'SSID: <tên>'
read -rs -p "Mat khau: " P; echo
sudo nmcli con add type wifi ifname wlan0 con-name <tên> ssid <tên> wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$P" connection.autoconnect-priority 10; unset P
sudo nmcli con up <tên>
```

---

## 10. Tài liệu chi tiết

| File | Nội dung |
|---|---|
| [`docs/Huong_dan.md`](docs/Huong_dan.md) | Hướng dẫn đầy đủ: chuẩn bị máy, từng hạng mục trên sim và cách kiểm chứng, kết quả thí nghiệm sim, phần cần phần cứng (OAK-D, TF, micro, webcam, ArUco), giao tiếp với nhóm |
| [`docs/Thu_nghiem_robot_that.md`](docs/Thu_nghiem_robot_that.md) | Thử nghiệm A → B trên robot thật: pipeline, thiết kế, bố trí, tiêu chí, các bước, phiếu ghi, sự cố |
| [`docs/FSM.md`](docs/FSM.md) | Behavior Manager: trạng thái, chuyển trạng thái, cách vá Nav2 |
| [`docs/Viec_con_lai.md`](docs/Viec_con_lai.md) | Hiện trạng và việc còn lại của toàn dự án |

Model nhận diện người: MobileNet-SSD (Caffe, PASCAL VOC – lớp 15 = person), file từ
[djmv/MobilNet_SSD_opencv](https://github.com/djmv/MobilNet_SSD_opencv) (gốc: chuanqi305/MobileNet-SSD).
Ảnh kiểm thử `ros2_ws/src/hri_perception/test/data/basketball1.png` lấy từ mẫu của OpenCV.
