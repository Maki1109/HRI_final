# Hướng dẫn công việc của Sang – Perception, HRI & Social Yielding

Đề tài nhóm: **Context-Adaptive Human Approaching and Yielding for Multimodal HRI on TurtleBot 4**.
Phần của Sang: PER.01–PER.11 (nhận biết người, lệnh đa phương thức, ArUco, Web App) và **Social Yielding**
(P4.1 dự đoán, P4.2 xung đột TTCA, P4.3 chính sách có hysteresis).

Ký hiệu: ✅ đã làm và đã kiểm chứng · 🟡 code đã xong, cần phần cứng/người để kiểm chứng · ⬜ chưa làm

---

## 0. Bảng trạng thái

| Mã | Việc | Trạng thái | Kiểm chứng |
|---|---|---|---|
| PER.01 | Mock human publisher (kịch bản, nhiễu, mất mẫu) | ✅ | unit test + chạy sim |
| PER.02 | Người di chuyển trong Gazebo (spawn, bám quỹ đạo, ground truth) | ✅ | 6 lượt sim end-to-end |
| PER.03 | Phát hiện người bằng OAK-D (NN trên camera) | 🟡 | NN chạy trên robot (RGB, ~10 Hz, 12/2026); `oakd_human_detector` chế độ `rgb_lidar` cần thử với `/scan` (C.1) |
| PER.04 | Tracking + ID (Kalman + Hungarian + gating) | ✅ | sim: recall 82–96 %, 2–10 ID switch/lượt |
| PER.05 | Vị trí người | ✅ sim (LiDAR) / 🟡 thật (OAK-D depth) | sim RMSE 0.07–0.09 m; **đo trên robot thật** (C.2) |
| PER.06 | Chuyển sang frame map (TF) | ✅ sim / 🟡 thật | kiểm tra TF robot thật (C.3) |
| PER.07 | Vận tốc người | ✅ | sim: sai số TB 0.02–0.03 m/s |
| PER.08 | Lệnh giọng nói tiếng Việt | ✅ backend text / 🟡 micro (Vosk) | parser có unit test; **cần micro** (C.5) |
| PER.09 | Cử chỉ tay (MediaPipe) | 🟡 | phân loại có unit test; **cần webcam** (C.6) |
| PER.10 | ArUco tìm kiện hàng | ✅ sim / 🟡 thật | sim: sai số tới tâm kiện TB 0.05–0.07 m (B.5); **in marker + calib** (C.7) |
| PER.11 | Web App (bản đồ, người, kiện hàng, đường dẫn, nút lệnh) | ✅ | chạy trên sim, cổng 8080 |
| P4.1 | Dự đoán chuyển động người (vận tốc hằng) | ✅ | unit test + sim |
| P4.2 | Xung đột: TTCA theo path, d_min, đo khe trống hành lang | ✅ | unit test + sim |
| P4.3 | Chính sách CONTINUE/AVOID/SLOW_DOWN/YIELD/CLEAR_TO_RESUME/BLOCKED + hysteresis | ✅ | unit test + sim (bảng B.8) |
| — | Thí nghiệm so sánh proposed vs Standard Nav2 trên sim | ✅ hẹp + rộng, 2 lượt mỗi cấu hình | `results/summary.csv` |
| — | Chạy cả hệ trên TurtleBot 4 thật | ⬜ | làm theo C.8–C.9 |
| — | Đi vòng thật sự khi AVOID (lệch làn) | ✅ sim | `/hri/avoid_path` + driver / FSM (B.4, B.8f) |
| TL.06–07 | Behavior Manager (FSM) + nhớ nhiệm vụ, tự tiếp tục | ✅ sim | `behavior_manager`, `docs/FSM.md`; thí nghiệm `USE_FSM=1` |

Unit test: **90/90 pass** (cập nhật 2026-12-08).

---

## A. Chuẩn bị máy (làm một lần)

```bash
cd ~/Downloads/turtlebot_simulation/hri_final
./scripts/build.sh            # colcon build: hri_msgs, hri_perception, hri_sim_tools
source scripts/env.sh         # mọi terminal chạy SIM đều source file này
```

`env.sh` tự làm mấy việc sau:
- gỡ Anaconda khỏi PATH;
- đặt `PYTHONNOUSERSITE=1`: `~/.local` có numpy 2.x làm hỏng cv2 của ROS;
- dùng env sim của workspace cha (`ROS_DOMAIN_ID=42`);
- sinh world `hri_lab` và bản đồ `maps/hri_lab.yaml` nếu chưa có.

Cấu trúc:
```
hri_final/
  scripts/        01_sim.sh 02_nav.sh 03_perception.sh 04_yield_test.sh run_experiment.sh
                  05_robot_perception.sh robot_env.sh mock.sh voice.sh gesture.sh rviz.sh stop_all.sh
                  setup_extras.sh make_markers.py
  sim/            make_hri_lab.py (world + map + texture ArUco), hri.rviz
  maps/           hri_lab.pgm/.yaml (bản đồ ground truth của world)
  ros2_ws/src/
    hri_msgs/         message chung của nhóm (mục D)
    hri_perception/   node + core/ (thuật toán thuần Python, test được không cần ROS)
    hri_sim_tools/    clock_throttle (C++) – giảm tần số /clock cho node Python
  results/        summary.csv, CSV từng lượt, logs_sim_20261202/
  docs/           file này
```

Thư viện tuỳ chọn (cần Internet):
- `./scripts/setup_extras.sh --voice`: Vosk và model tiếng Việt;
- `./scripts/setup_extras.sh --gesture`: MediaPipe.

Cả hai cài vào `hri_final/.pydeps`, không đụng Python hệ thống.

---

## B. Phần đã làm trên sim – cách chạy và kiểm chứng

### Chạy demo đầy đủ (4 terminal, mỗi terminal `source scripts/env.sh` trước)

```bash
./scripts/01_sim.sh                     # Gazebo + TurtleBot 4 trong world hri_lab (--headless: không GUI)
GT_LOC=1 ./scripts/02_nav.sh            # map_server + định vị + Nav2 (GT_LOC=1: định vị ground truth, xem ghi chú)
./scripts/03_perception.sh narrow_corridor   # người Gazebo + LiDAR detector + tracker + yielding + ArUco + web
./scripts/04_yield_test.sh narrow       # robot chạy lộ trình qua hành lang hẹp và phản ứng với yielding
```
Muốn xem trực quan: `./scripts/rviz.sh` và mở trình duyệt `http://localhost:8080`.
Tắt hết: `./scripts/stop_all.sh`. Lệnh này tắt **mọi** tiến trình ROS/Gazebo trên máy.

**Ghi chú về định vị:**
- `02_nav.sh` mặc định dùng AMCL với tham số sim `config/localization_sim.yaml`.
  - Với tham số gốc của TurtleBot 4, ước lượng từng nhảy 0.77 m ở cửa hành lang hẹp rồi không hồi phục (sai số TB 0.66 m).
  - Với file mới, sai số TB 0.06–0.10 m, lớn nhất ~0.12 m (3 lượt, 2026-12-02).
- Thí nghiệm so sánh thuật toán dùng `GT_LOC=1`: node `gt_localizer` phát TF map→odom từ pose thật của Gazebo, để cô lập biến định vị.
- Thí nghiệm với AMCL: `LOC=amcl ./scripts/run_experiment.sh ...`.
- Đo sai số định vị bất kỳ lúc nào: `/usr/bin/python3 scripts/loc_monitor.py`.

Kịch bản người (`03_perception.sh <tên>`), định nghĩa trong `core/scenarios.py`:

| Kịch bản | Mô tả |
|---|---|
| `caller_only` | Chỉ có người gọi đứng ở bàn |
| `crossing` | Người đi cắt ngang đường robot |
| `narrow_corridor` | Người đi ngược chiều trong hành lang 1.0 m. Kích hoạt khi robot tới (1.2, −1.6) |
| `wide_corridor` | Người đi trong hành lang 2.5 m rồi rẽ xuống cửa hành lang – thực tế gặp robot ở **cửa hành lang** (cắt ngang) |
| `wide_headon` | Người đi ngược chiều suốt hành lang 2.5 m, gặp robot **giữa hành lang**. Kích hoạt khi robot tới cửa hành lang (2.4, 2.675). Dùng cho trường hợp 1 (vòng tránh) |
| `blocker` | Người đứng chắn hành lang 25 s rồi rời đi |
| `long_blocker` | Người đứng chắn hành lang lâu (thử BLOCKED) |
| `direction_change` | Người đổi hướng đột ngột |
| `near_package` | Người làm việc gần kiện hàng |
| `full_demo` | Demo tổng hợp |

### B.1 PER.01 – Mock human ✅
```bash
./scripts/mock.sh crossing            # phát /hri/humans (TrackedHumanArray) không cần Gazebo
```
- Tham số `mode:=detections` phát `/hri/humans/detections_mock` để thử tracker.
- `noise_std`, `dropout` giả lập nhiễu và mất mẫu.
- Service `/hri/mock/restart` chạy lại kịch bản.

Dùng mock để Huy/Quân phát triển song song mà không cần perception thật.

### B.2 PER.02 – Người trong Gazebo ✅
`gz_human_mover`:
- Spawn mỗi người là một hình trụ cao 1.45 m có plugin VelocityControl và OdometryPublisher.
- Tự mở `ros_gz_bridge` cho topic của từng người.
- Bám quỹ đạo theo luật `v = v_ref + kp·(p_ref − p)`.
- Phát ground truth lên `/hri/humans_ground_truth`.

Lỗi đã sửa: Gazebo xử lý `remove` bất đồng bộ, nên trước đây lệnh remove có thể xoá luôn model vừa spawn. Giờ node chỉ remove model đang tồn tại, chờ nó biến mất rồi mới create, và kiểm tra lại sau khi create.

`perfect_perception:=true` bỏ qua detector: ground truth được phát thẳng lên `/hri/humans`, dùng để thử yielding riêng.

### B.3 PER.04–07 – Phát hiện, tracking, vị trí, vận tốc ✅ (sim)

Pipeline: `/scan` → `lidar_human_detector` → `/hri/humans/detections_lidar` → `human_tracker` → `/hri/humans`.

- **Detector:**
  - Tách cụm LiDAR theo bước nhảy khoảng cách; giữ cụm rộng 0.08–0.75 m.
  - Bỏ cụm có > 40 % điểm nằm trên vật cản của bản đồ tĩnh.
  - Bỏ scan khi robot quay nhanh hơn 0.5 rad/s, vì scan bị nhoè.
- **Tracker:** Kalman vận tốc hằng; ghép bằng Hungarian với cổng Mahalanobis 3.5 và Euclid 1 m. Track xác nhận sau 3 lần thấy, xoá sau 1.5 s mất dấu.
- **Đánh giá:** `tracker_eval` so với ground truth và in recall, RMSE, sai số vận tốc, ID switch, track thừa.

### B.4 Social Yielding P4.1–P4.3 ✅

Node `yield_decision`:
- Đầu vào: `/hri/humans`, `/plan`, `/map`, `/odom`, TF.
- Đầu ra:
  - `/hri/yield_decision` (`YieldDecision`);
  - `/speed_limit` (khi bật `publish_speed_limit`);
  - marker RViz.

- **P4.1:** dự đoán người theo vận tốc hằng trong horizon 6 s, bước 0.1 s.
- **P4.2:**
  - Robot được giả định đi dọc `/plan` ở 0.26 m/s.
  - Tìm t* (TTCA) và d_min giữa robot và từng người. Xung đột khi d_min < 1.2 m.
  - Đo **khe trống** bằng ray casting trên bản đồ tại điểm gặp: `gap = max(L − h − 0.5, R + h − 0.5)`. Đủ đi vòng khi `gap ≥ 0.36 + 0.08 m`.
- **P4.3:** áp các luật theo thứ tự ưu tiên rồi qua hysteresis:
  - Tăng mức ngay lập tức.
  - Giảm mức sau `min_dwell` 1 s.
  - Đường thông 2 s → `CLEAR_TO_RESUME`.
  - **Chờ người đi qua** (thêm 2026-12-02): đang YIELD thì chưa CLEAR nếu còn người trong 3 m đang tiến về **vị trí hiện tại** của robot và sẽ vào trong 1.5 m. Check này không phụ thuộc `/plan`.
    - Lý do: robot đứng yên, goal đã huỷ, nên dự đoán theo plan bị nhiễu (nhất là với AMCL), làm CLEAR bật/tắt trong khi người vẫn đang đi tới.
  - **Đứng tránh sang bên** (thêm 2026-12-02, `find_wait_spot()`): khi YIELD vì người đang đi tới, chọn chỗ chờ cách robot 0.4–1.0 m. Điều kiện:
    - cách tường ≥ 0.35 m; cách mọi người ≥ 1 m;
    - xa quỹ đạo dự đoán của người hơn chỗ hiện tại ≥ 0.3 m; trên đường tới đó robot không được lại gần lối người.
    - Nếu người đang ở trong lối hẹp, hướng dự đoán "bám" theo trục lối đi, vì vận tốc lệch vài độ là chỗ chờ đã sai cả mét.
    - Chỗ chờ phát trên `/hri/yield_wait_pose` (`PoseStamped`; hướng = hướng robot lúc dừng). Không tìm được thì đứng yên như cũ.
  - **Lệch làn khi AVOID** (thêm 2026-12-03, `find_avoid_path()`): xung đột nhưng khe đủ rộng thì không dừng mà đi vòng.
    - Tại chỗ sẽ gặp người, chọn độ lệch ngang so với lộ trình để cách làn người `avoid_separation` (1.0 m), giới hạn bởi tường (`avoid_wall_clearance` 0.4 m); chọn phía đạt khoảng cách lớn hơn, hoà thì bên phải.
    - Phát 2 điểm (trước / sau chỗ gặp ±0.6 m) trên `/hri/avoid_path` (`nav_msgs/Path`). FSM (hiện là driver) chèn vào đầu lộ trình còn lại và gửi goal thay thế, robot không dừng.
    - Áp dụng cả với người đứng yên sát lối đi (Nav2 tự né chỉ cách ~0.7 m, chạm ngưỡng dừng an toàn).
    - Tính lại khi người gây xung đột đổi; chỗ gặp gần hơn 0.8 m (`avoid_min_ahead`) thì không lệch (để dừng an toàn lo). Lộ trình đã lệch đủ thì không lệch chồng thêm.
  - Trong lúc nhường, "đã thông chưa" được đánh giá **như thể robot đứng ở điểm nhường và đi tiếp lộ trình đã lưu** (vì `/plan` lúc này chỉ là đường tới chỗ chờ).
  - **Bóng ma:** người gây nhường đường mà mất khỏi danh sách track (vd. góc tường che khi robot đã sang bên) thì được dự đoán tiếp theo vận tốc không đổi, tối đa 8 s.
    - Bỏ bóng ma khi thấy lại người gần vị trí dự đoán (kể cả ID mới), hoặc khi vị trí đó trong tầm nhìn mà quá 2.5 s vẫn không thấy.
  - YIELD quá 20 s → `BLOCKED`.

Bảng luật:

| Điều kiện | Quyết định |
|---|---|
| Người phía trước, d < 0.7 m và (đang tới gần hoặc khe không đủ) | YIELD |
| Xung đột, khe không đủ, t* ≤ 6 s hoặc d ≤ 2.5 m | YIELD |
| Xung đột, khe không đủ, còn xa | SLOW_DOWN |
| Người đổi hướng đột ngột (≥ 60°, có ≥ 3 mẫu ổn định trước/sau) trong 3 m | SLOW_DOWN |
| Xung đột nhưng khe đủ | AVOID |

Lỗi đã sửa: người đứng yên có vận tốc ước lượng nhiễu từng gây "đổi hướng" giả. Giờ lịch sử hướng bị xoá khi người đi chậm, và chỉ báo đổi hướng khi cả nhóm mẫu cũ lẫn nhóm mẫu mới đều ổn định.

Cách test driver phản ứng (`yield_test_driver`):
- YIELD hoặc BLOCKED: huỷ goal Nav2, robot dừng.
- CLEAR_TO_RESUME: gửi lại phần lộ trình còn lại.
- `baseline`: bỏ qua yielding (Standard Nav2).

### B.5 PER.10 – ArUco trên sim ✅

Kiện hàng `package_jetson` đặt ở (9.2, 0), có marker 6X6_50 id 7 cạnh 0.3 m trên 3 mặt. `aruco_detector`:
- Đầu vào: ảnh và camera_info của OAK-D, cộng TF.
- Đầu ra: `/hri/package` (`PackageDetection`, toạ độ map), ảnh debug, marker.

- `box_depth` (sim 0.4 m): detector lùi từ mặt marker vào trong hộp nửa độ sâu theo pháp tuyến marker, nên `/hri/package` là **tâm hộp**.
- Ảnh có marker được xếp hàng tới khi có TF tại đúng stamp ảnh. Detector **không bao giờ** phát toạ độ frame camera lên `/hri/package`.
  - Bản cũ làm vậy khi TF trễ, và ~40 % bản tin bị sai frame.

Kết quả 2026-12-02 (5 lượt, cả GT lẫn AMCL): sai số tới tâm kiện trung bình 0.05–0.07 m, lớn nhất 0.15–0.28 m. Mỗi lượt thấy kiện 300–350 lần.
- Trước khi sửa: ~0.5 m.

Web App đã nhận kiện hàng và vẽ đường dẫn A* từ bàn người dùng (1.5, 2.2) tới đó: 10 điểm, dài 10 m.

### B.6 PER.11 – Web App ✅
`web_dashboard` dùng `http.server` của Python, không cần rosbridge. Mở `http://localhost:8080`:
- bản đồ, robot, người (có ID và vector vận tốc), plan của Nav2;
- kiện hàng tìm được, đường dẫn tới kiện, quyết định yielding, trạng thái nhiệm vụ (`/hri/task_status`);
- nhật ký sự kiện;
- nút lệnh `come_here`, `find_package jetson`, `stop`, `resume`, `go_home`, phát lên `/hri/command`.

API cho nhóm:
- `GET /api/state` (JSON trạng thái);
- `GET /api/map`;
- `POST /api/command` với body `{"intent": "...", "target": "..."}`.

### B.7 PER.08 / PER.09 – Lệnh giọng nói và cử chỉ
```bash
./scripts/voice.sh text      # gõ: "con sen đến đây", "tìm kiện hàng jetson", "dừng lại", "tiếp tục", "về nhà"
./scripts/voice.sh vosk      # micro thật (C.5)
./scripts/gesture.sh 0       # webcam /dev/video0 (C.6)
```
- Parser bỏ dấu, nhận wake word tuỳ chọn và phân biệt "đúng rồi" (confirm) với "dừng" (stop).
- Cử chỉ: bàn tay mở hoặc vẫy → `come_here`; nắm tay → `stop`; giơ ngón cái → `confirm`. Có lọc theo cửa sổ thời gian và cooldown.

### B.8 Thí nghiệm sim và kết quả ✅

```bash
./scripts/run_experiment.sh narrow_corridor narrow            # proposed
./scripts/run_experiment.sh narrow_corridor narrow baseline   # Standard Nav2
./scripts/run_experiment.sh wide_corridor wide
./scripts/run_experiment.sh wide_corridor wide baseline
```
`run_experiment.sh` chạy một lượt sạch từ đầu tới cuối: sim mới → `GT_LOC` → Nav2 (tự thử lại nếu bringup lỗi) → perception → driver → tắt.
- Lặp nhiều lượt: `RUNS=5 ./scripts/run_experiment.sh ...`.
- Script chạy trong ROS domain và Gazebo partition riêng (`EXP_DOMAIN`, mặc định 78) và **chỉ tắt tiến trình của chính nó**, không đụng ROS khác trên máy.
- Driver dừng sau 180 s thời gian mô phỏng (`DRIVER_TIMEOUT`) và ghi `success=False`.
- Log: `results/logs/<kịch bản>_<giờ>_*.log`.

Kết quả 2026-12-02 (`results/summary.csv`). Lượt 1 chạy lúc 02:00, lượt 2 lúc 11:30:

| Cấu hình | Lượt | Thành công | Thời gian | K/c nhỏ nhất tới người | Số lần dừng | Thời gian nhường |
|---|---|---|---|---|---|---|
| **proposed – hẹp** | 1 / 2 | ✅ / ✅ | 57.0 / 57.7 s | **0.87 / 0.86 m** | 1 / 1 | 3.5 / 3.6 s |
| baseline – hẹp | 1 / 2 | ✅ / ❌ kẹt | 58.4 / 180 (hết giờ) s | 0.51 / 0.32 m | 0 / 0 | 0 / 0 |
| proposed – rộng | 1 / 2 | ✅ / ✅ | 50.9 / 50.9 s | 0.58 / 0.56 m | 3 / 3 | 7.7 / 7.8 s |
| baseline – rộng | 1 / 2 | ✅ / ✅ | 43.5 / 43.2 s | 0.46 / 0.46 m | 0 / 0 | 0 / 0 |

Tracker trên các lượt hợp lệ: recall 82–96 %, RMSE vị trí 0.06–0.09 m, sai số vận tốc 0.02–0.03 m/s.

Nhận xét trung thực:
- **Hành lang hẹp:** đúng hành vi mong muốn, và lặp lại được.
  - Log cả 2 lượt: `YIELD: người đi tới, t*≈5.8 s (khe trống ~0.15 m không đủ)`.
  - Robot dừng ở đầu hành lang, đợi người đi qua, rồi CLEAR_TO_RESUME. Khoảng cách tối thiểu ~0.87 m.
  - **Baseline kẹt 2 trên 3 lượt:** robot và người gặp nhau giữa hành lang. DWB báo "No valid trajectories / Trajectory Hits Obstacle"; robot đứng đối mặt người tới hết giờ, khoảng cách tối thiểu 0.32 m.
    - Một lượt kẹt lúc 11:20 không được ghi vào CSV, vì khi đó timeout của driver dài hơn timeout ngoài. Đã sửa.
    - Đây là lập luận chính cho yielding: không nhường thì trong hành lang hẹp dễ deadlock.
- **Hành lang rộng:** mong muốn là AVOID (đi vòng, không dừng).
  - Thực tế cả 2 lượt đều có 3 lần dừng ngắn, vì lộ trình test ép robot đi giữa hành lang (y = 2.675) trong khi người đi ở y = 3.2. Hai bên chỉ cách nhau 0.52 m tâm-tâm, dưới ngưỡng an toàn 0.7 m.
  - Nav2 không tự lệch làn khi chỉ nhận AVOID. Robot vẫn an toàn hơn baseline (0.57 so với 0.46 m) nhưng chậm hơn ~7.5 s.
  - Cách sửa đúng là lệch làn khi AVOID, thuộc phần Navigation (D.2).
- Mỗi cấu hình mới có **2 lượt** (baseline hẹp tính cả lượt không ghi được là 3). Báo cáo cần ≥ 5 lượt mỗi cấu hình: `RUNS=5`.
- `results/summary_debug_runs.csv` gồm 3 lượt **không hợp lệ** (người không di chuyển hoặc TF lệch). Không dùng để báo cáo.

Ba lỗi hệ thống tìm ra khi chạy sim (đã sửa, nên biết khi viết báo cáo):
1. **`/clock` 150–330 Hz:** mỗi node rclpy có `use_sim_time` tốn ~25 % CPU chỉ để nhận clock.
   - 8 node cộng lại hơn 2 nhân CPU, làm TF trễ và AMCL trôi.
   - Sửa: `hri_sim_tools/clock_throttle` (C++) phát lại `/clock_throttled` ở 50 Hz; launch của dự án remap `/clock` sang đó.
2. **TF odom→base_link đến trễ tới ~1 s:** ghép pose với TF ở hai thời điểm khác nhau làm vật cản tĩnh (bàn, kệ) bị chiếu lệch khỏi bản đồ và thành "người giả".
   - `gt_localizer` giờ chỉ ghép khi có TF ở đúng stamp.
   - Kết quả: track thừa giảm từ 2.02 xuống 0.26 mỗi chu kỳ, RMSE từ 0.20 xuống 0.07 m.
3. **Người không xuất hiện trong Gazebo:**
   - Có lúc remove/create chạy sai thứ tự (B.2).
   - Có lúc `create` trả "OK" nhưng model biến mất ngay, ngay cả với sim mới.
   - Sửa: sau khi spawn, kiểm tra danh sách model và spawn lại phần thiếu, tối đa 3 lần.


#### B.8b Kiểm tra với AMCL (narrow, proposed)

| Lượt | Thành công | Thời gian | K/c nhỏ nhất | Dừng | Sai số định vị TB / max | Track thừa/chu kỳ |
|---|---|---|---|---|---|---|
| AMCL, tham số gốc TB4 | ❌ hết giờ | 180 s | 0.67 m | 6 | 0.66 / 1.00 m | 2.95 |
| AMCL, `localization_sim.yaml`, `static_tol` 0.12 | ❌ kẹt góc | 180 s | 0.36 m | 1 | 0.10 / 0.12 m | 2.08 |
| AMCL, `localization_sim.yaml`, `static_tol` 0.18 (lượt 1) | ✅ | 63.8 s | 0.59 m | 1 | 0.06 / 0.12 m | 0.49 |
| AMCL, `localization_sim.yaml`, `static_tol` 0.18 (lượt 2) | ✅ | 58.4 s | 0.42 m | 3 | 0.08 / 0.11 m | 0.39 |
| GT, `static_tol` 0.18 (đối chứng) | ✅ | 58.3 s | 0.77 m | 1 | 0 | 0.27 |

- `static_tol` (LiDAR detector) phải ≥ sai số định vị. Nếu nhỏ hơn, tường bị chiếu lệch khỏi bản đồ và thành "người".
  - Sim để 0.18; robot thật để 0.20 (`robot.yaml`).
  - Tăng lên 0.18 không làm giảm recall khi dùng GT (84 %).
- Lượt "kẹt góc": log cho thấy robot CLEAR **khi người còn đang đi ra khỏi hành lang**. Robot lách lên phía bắc tránh người rồi kẹt vào góc khối tường.
  - Thử tái hiện riêng phần góc tường (8 lượt: định vị lệch 7 cm, đi xuyên hoặc dừng rồi đi tiếp, nav2 gốc hoặc inflation nhẹ hơn): **0 lần kẹt** (`results/robustness_corner.csv`).
  - Vậy nguyên nhân là resume sớm, đã sửa bằng check "chờ người đi qua".
  - Driver vẫn có thêm phục hồi: lùi 0.2 m khi Nav2 abort.

#### B.8c Sau khi thêm "chờ người đi qua" (narrow, proposed)

| Lượt | Thành công | Thời gian | K/c nhỏ nhất | Dừng | Thời gian nhường |
|---|---|---|---|---|---|
| AMCL × 3 | 3/3 ✅ | 57.0–58.8 s | 0.34–0.40 m | 1 / 1 / 1 | 9.0–10.0 s |
| GT × 2 | 2/2 ✅ | 58.1–58.2 s | 0.44 / 0.44 m | 1 / 1 | 10.2 s |

So với trước khi sửa (GT: dừng 1, nhường ~3.5 s, k/c nhỏ nhất 0.77–0.90 m):
- ✅ Hết hiện tượng dừng–đi–dừng (AMCL trước đó có lượt dừng 3 lần) và không còn resume khi người đang đi ngang.
- ⚠️ Robot chờ lâu hơn (~10 s) và **khoảng cách nhỏ nhất giảm còn 0.34–0.44 m**.
  - Lúc đó robot đứng yên ở điểm dừng (≈ 1.93, −2.97), còn người mô phỏng đi ra theo lộ trình cố định (2.2, −3.43) → (0.4, −3.35), sát cạnh robot. Người mô phỏng không biết né robot.
  - Trước đây con số 0.77–0.90 m đẹp hơn chỉ vì robot resume sớm và tình cờ lách ra xa (chính hành vi đã gây kẹt góc).
- Hướng sửa tiếp: (a) vị trí chờ → **đã làm**, xem B.8d; (b) người mô phỏng biết né robot → chưa làm.

#### B.8d Sau khi thêm "đứng tránh sang bên" (narrow, proposed) – bản hiện tại

| Lượt | Thành công | Thời gian | K/c nhỏ nhất | Dừng | Thời gian nhường |
|---|---|---|---|---|---|
| AMCL × 4 | 4/4 ✅ | 62.9–63.9 s | 1.12–1.24 m | 1 mỗi lượt | 9.7–11.1 s |
| GT × 5 | 5/5 ✅ | 60.9–61.7 s | 1.25–1.30 m | 1 mỗi lượt | 9.6–10.0 s |

- Robot dừng ở cửa hành lang, đi lên phía bắc ~0.9 m tới chỗ chờ (≈ 1.9, −1.95), chờ người ra khỏi hành lang và đi qua điểm nhường, rồi quay lại qua waypoint cửa hành lang (2.4, −3.43) để đi tiếp.
- Khoảng cách nhỏ nhất tăng từ 0.34–0.44 m (B.8c) lên **1.12–1.30 m**; thời gian chỉ thêm ~3–5 s.
- Các lỗi tìm ra và sửa khi làm tính năng này (đều có trong code, ghi lại để Quân/Huy biết khi viết FSM):
  - Gửi goal chỗ chờ ngay sau lệnh cancel → Nav2 huỷ luôn goal mới. Driver gửi goal chỗ chờ để **thay thế** (preempt); chỉ cancel nếu 0.25 s không có chỗ chờ.
  - Gửi goal lộ trình để thay thế goal chỗ chờ khi robot đang đứng ở chỗ chờ → Nav2 báo "succeeded" ngay cho goal mới. Phải **cancel goal chỗ chờ, đợi xong** rồi mới gửi. Driver cũng kiểm tra lại: báo succeeded mà còn cách đích > 0.5 m thì gửi lại.
  - Từ chỗ chờ, waypoint cửa hành lang đã bị bỏ → planner chọn đường vòng qua hành lang rộng. Khi resume, **thêm lại waypoint vừa bỏ**.
  - Vết của người vừa đi qua còn trong costmap (robot ở chỗ chờ không quét lại được) → "Failed to make progress", lượn ~25 s. Khi resume, **xoá costmap local + global**.
- Kiểm tra hồi quy: hành lang rộng và người đứng chắn → xem B.8e.

#### B.8e Kiểm tra hồi quy (GT, proposed)

| Kịch bản | Thành công | Thời gian | K/c nhỏ nhất | Dừng | Ghi chú |
|---|---|---|---|---|---|
| wide × 2 | 2/2 ✅ | 47.9 / 47.9 s | 0.56 / 0.56 m | 2 / 2 | dừng khẩn cấp (người < 0.7 m) → đứng yên, không tránh sang bên |
| blocker × 1 | 1/1 ✅ | 72.6 s | 0.64 m | 1 | người đứng yên → không tránh sang bên; chờ 24.7 s rồi đi tiếp |

- Lần thử đầu, ở hành lang rộng robot tránh sang bên cả khi dừng khẩn cấp (người đã cách < 0.7 m), làm kết quả kém đi: 0.33–0.43 m, có lượt 73.6 s.
  - Đã thêm điều kiện: chỉ tránh sang bên khi mọi người còn cách ≥ 1.5 m (`wait_min_human_dist`). Các lượt lỗi chuyển sang `results/summary_debug_runs.csv`.

#### B.8f Sau khi thêm "lệch làn khi AVOID" (2026-12-03, GT, proposed)

```bash
LABEL_SUFFIX=_headon ./scripts/run_experiment.sh wide_headon wide
```

| Kịch bản | Thành công | Thời gian | K/c nhỏ nhất | Dừng | Lệch làn |
|---|---|---|---|---|---|
| wide_headon × 1 | ✅ | 43.1 s | 0.72 m | **0** | 2 (người gọi đứng ở bàn; người đi ngược chiều) |
| narrow (hồi quy) × 1 | ✅ | 61.6 s | 1.28 m | 1 | 0 – vẫn đứng tránh sang bên như B.8d |

- So với trước: hành lang rộng dừng 2–3 lần, 47–52 s. Giờ robot lệch xuống y ≈ 2.08 (giữa hành lang là 2.675), đi ngang người cách ~1.2 m.
- K/c nhỏ nhất 0.72 m là tới **người gọi đứng ở bàn** (1.5, 2.2), nằm gần như trên lộ trình từ dock; không phải người đi ngược chiều.
- Lỗi tìm ra khi chạy, đã sửa:
  - Không lệch làn với người đứng yên → Nav2 đi sát người gọi 0.68 m → dừng an toàn.
  - Chỉ tìm điểm lệch làn trong 1 s đầu của AVOID → bỏ lỡ người đi ngược chiều tới sau. Giờ tính lại khi người gây xung đột đổi.
  - Driver chờ undock không giới hạn → một lượt treo. Giờ quá 30 s thì gửi lại (tối đa 3 lần).
- 2 lượt trước khi sửa đã chuyển sang `results/summary_debug_runs.csv`.
- **Mới 1 lượt** – cần `RUNS=5`.

---

## C. Phần cần phần cứng – hướng dẫn chi tiết

> **An toàn:**
> - Luôn có một người đứng cạnh robot, sẵn sàng bấm dừng: phím `k` trong teleop, hoặc
>   `ros2 service call /e_stop irobot_create_msgs/srv/EStop "{e_stop_on: true}"`.
> - Mỗi lần chỉ **một người** gửi `/cmd_vel` hoặc goal.
> - Thử ở tốc độ thấp trước.

### C.0 Kết nối TurtleBot 4 (Humble, Domain 0, Discovery Server)

Chi tiết đầy đủ trong `../turtlebot4_kit/Huong dan.md`. Tóm tắt:
1. Laptop và robot cùng mạng WiFi.
2. Tìm IP WiFi của robot. IP do DHCP cấp nên có thể đổi sau mỗi lần bật.
   - Cắm ethernet: `../turtlebot4_kit/scripts/ethernet_setup.sh up`.
   - `ssh ubuntu@192.168.185.3`, rồi chạy `hostname -I`.
   - Không dùng `turtlebot4.local`: tên này thường trỏ tới robot khác.
3. Ghi IP vào `ROBOT_WIFI_IP` trong `../turtlebot4_kit/robot_config/robot.conf`, hoặc truyền khi source: `source scripts/robot_env.sh 10.11.x.x`.
4. Kiểm tra:
   - `../turtlebot4_kit/scripts/verify_robot.sh` phải in `OK`;
   - `../turtlebot4_kit/scripts/check_robot.sh` báo pin, dock, `/scan`.
5. Mọi terminal làm việc với **robot thật** dùng `source scripts/robot_env.sh`, **không** dùng `env.sh`: `env.sh` đặt Domain 42 cho sim nên sẽ không thấy robot.
6. Nếu `ros2 topic list` chỉ thấy `/parameter_events` và `/rosout`: kiểm tra IP, rồi `ros2 daemon stop; ros2 daemon start`.

### C.1 PER.03 – Bật mạng nhận diện người trên OAK-D

Mặc định TurtleBot 4 chỉ phát ảnh màu, không chạy mạng nơ-ron. Cần bật MobileNet-SSD chạy **trên chip của camera**, nên Raspberry Pi không phải xử lý ảnh.

> **Đã thử trên robot thật (12/2026):** chế độ *spatial* (RGBD + NN, có depth stereo) làm Pi báo `usb ... over-current`, camera rớt (`Device already closed`), có lần kéo theo LiDAR và treo cả hub USB (`hub_ext_port_status failed (err = -110)`, phải ngắt điện hẳn robot mới hết). Vì vậy dùng **NN trên ảnh màu** (`i_nn_type: rgb`, không stereo) → khung 2D `/oakd/nn/detections`; `oakd_human_detector` (chế độ `rgb_lidar`) lấy **hướng** từ khung và **khoảng cách** từ `/scan`. Chế độ RGB + NN chạy ổn định, ~10 Hz, phát hiện người score 0.95–1.0.
> Chỉ quay lại *spatial* khi camera có nguồn riêng (OAK Y-Adapter hoặc hub USB 3 có nguồn) – khi đó đặt `oakd_human_detector.mode: spatial`.
>
> **Cập nhật chiều 08/12/2026:** cả NN trên ảnh màu (*rgb*) cũng lúc được lúc không – có lần quá dòng ngay khi camera dựng pipeline, LiDAR rớt theo. **Cách đang dùng mặc định:** camera chỉ phát ảnh màu thường (cấu hình gốc `oakd_pro.yaml.rgb_ok`, `i_nn_type: none` – chưa lần nào quá dòng), **laptop** chạy MobileNet-SSD (`rgb_person_detector`, OpenCV DNN, ~20 ms/khung) trên ảnh nén `/oakd/rgb/preview/image_raw/compressed` và phát `/hri/oakd/detections_2d`. `perception_robot.launch.py` mặc định `oakd_nn:=laptop`; muốn NN trên chip: `oakd_nn:=camera` và làm các bước 1–4 dưới đây.
> - Model: `models/mobilenet_ssd/MobileNetSSD_deploy.{prototxt,caffemodel}` (github `djmv/MobilNet_SSD_opencv`). Kiểm thử: `python3 -m pytest -q ros2_ws/src/hri_perception/test/test_ssd_detector.py`.
> - Đánh đổi: phụ thuộc WiFi (ảnh nén ~10 KB/khung). Node in `ảnh/s` và độ trễ mỗi 5 s – dưới ~5 ảnh/s thì tracker dễ mất người.
> - Chạy thử riêng: `ros2 run hri_perception rgb_person_detector --ros-args -p publish_debug:=true`, xem ảnh có khung bằng `ros2 run rqt_image_view rqt_image_view /hri/oakd/detections_2d/debug/compressed`.

1. SSH vào robot và xem cấu hình camera đang dùng:
   ```bash
   ssh ubuntu@<IP>
   ls /opt/ros/humble/share/turtlebot4_bringup/config/     # oakd_pro.yaml (TB4 Standard) hoặc oakd_lite.yaml (Lite)
   ros2 param list /oakd | grep -iE "nn|pipeline"          # xem tên tham số thật của driver trên robot
   ```
2. Sao lưu rồi sửa file yaml tương ứng: `sudo cp oakd_pro.yaml oakd_pro.yaml.bak`, rồi `sudo nano oakd_pro.yaml`.
   - Thêm hoặc sửa dưới `/oakd: ros__parameters:` theo kiểu `depthai_ros_driver` 2.x. Đối chiếu tên với bước 1.
   ```yaml
   camera:
     i_pipeline_type: RGB         # KHÔNG bật RGBD (stereo) – quá dòng USB trên Pi
     i_nn_type: rgb               # NN trên ảnh màu -> khung 2D
   nn:                            # cùng cấp với camera: và rgb: (thụt 4 dấu cách dưới ros__parameters)
     i_nn_config_path: depthai_ros_driver/mobilenet   # KHÔNG có đuôi .json; MobileNet-SSD VOC: lớp 15 = person
     i_disable_resize: false
   ```
3. Khởi động lại dịch vụ robot **đúng cách** (`restart` dễ chạy chồng hai bản launch → rplidar `buffer overflow`, OAK-D `X_LINK_DEVICE_ALREADY_IN_USE`):
   ```bash
   sudo systemctl stop create3-republisher.service turtlebot4.service; sleep 5
   pgrep -af 'rplidar|component_container|create3_republisher' || echo "sach"
   sudo systemctl start turtlebot4.service create3-republisher.service
   ```
   Đợi khoảng 1 phút. Khi robot nằm trên dock, TurtleBot 4 tắt camera: gọi `ros2 service call /oakd/start_camera std_srvs/srv/Trigger`.
   Kiểm tra nguồn: `sudo dmesg | grep -i over-current` không có dòng mới, `vcgencmd get_throttled` = `0x0`.
4. Trên laptop (`source scripts/robot_env.sh`):
   ```bash
   ros2 topic list | grep nn                          # phải có /oakd/nn/detections
   ros2 topic hz /oakd/nn/detections                  # ~10–15 Hz là được
   ros2 topic echo --once /oakd/nn/detections         # đứng trước camera: results[].hypothesis.class_id = "15"
   ```
   - Nếu topic tên khác: đặt `oakd_human_detector.input_topic` trong `config/robot.yaml`.
   - Nếu `class_id` là chữ (`"person"`) hoặc số khác: sửa `person_labels`.
5. Chạy thử riêng node (cần `/scan` và TF `map` – chạy localization trước; `debug:=true` in góc và khoảng cách):
   ```bash
   ros2 run hri_perception oakd_human_detector --ros-args --params-file ros2_ws/src/hri_perception/config/robot.yaml -p debug:=true
   ros2 topic echo /hri/humans/detections_oakd
   ```
   - Log `không có điểm LiDAR`: chân người bị vật thấp che, hoặc người ngoài `max_range`.
   - Người đứng lệch trái/phải mà góc in ra lệch rõ so với thực tế: đặt `hfov_deg` (thử 64–69) thay cho K của camera_info.
6. Nếu Pi quá tải (CPU > 90 %, ảnh giật): giảm FPS camera (`rgb.i_fps: 10`). Hoặc tắt preview không dùng, vì ArUco chỉ cần `preview`.

**Sản phẩm cần nộp:** ảnh chụp RViz hoặc web có người được phát hiện, tần số topic, CPU của Pi.

### C.2 PER.05 – Đo độ chính xác vị trí (depth)

1. Đánh dấu trên sàn bằng băng dính các điểm cách camera 1, 2, 3, 4 m, ở 3 góc: 0° và ±20°.
2. Robot đứng yên (đã undock), một người đứng lần lượt ở từng điểm. Mỗi điểm ghi khoảng 10 s:
   ```bash
   ros2 topic echo /hri/humans/detections_oakd --csv > per05_1m_0deg.csv
   ```
   - Hoặc `ros2 bag record /hri/humans/detections_oakd /hri/humans /tf /tf_static`.
3. Toạ độ thật: đo bằng thước từ tâm robot. Lấy pose robot trong map bằng `ros2 run tf2_ros tf2_echo map base_link`.
4. Tính sai số trung bình, độ lệch chuẩn và tỉ lệ phát hiện theo khoảng cách. Vẽ sai số theo khoảng cách.
5. Ghi hệ số sai số vào `oakd_human_detector.meas_std_per_m` (mặc định 0.03 m/m) và `human_tracker.source_meas_std.oakd`.
   - Tracker dùng các số này để tin OAK-D ít hay nhiều so với LiDAR.

Lưu ý:
- Chế độ `rgb_lidar`: khoảng cách là của **LiDAR tại chân người** (độ cao ~0.2 m) theo hướng phần giữa khung bao. Chân bị che hoặc người đứng sát vật khác sẽ lệch. Ghi chú các trường hợp đó; nên đo thêm sai số **góc** (±20°) vì nó phụ thuộc hiệu chỉnh camera.
- Điểm đo nên tránh nắng chiếu trực tiếp.

### C.3 PER.06 – Kiểm tra TF trên robot thật

```bash
ros2 run tf2_tools view_frames            # tạo frames.pdf: phải có map→odom→base_link→...→oakd_rgb_camera_optical_frame
ros2 run tf2_ros tf2_echo map oakd_rgb_camera_optical_frame
```
- Frame trong `/oakd/nn/detections` (`header.frame_id` = `oakd_rgb_camera_optical_frame`) và frame của `/scan` phải có trong cây TF.
  - Nếu tên khác (vd. `oakd_rgb_camera_frame`), đặt `frame_override` của `oakd_human_detector`.
- Kiểm tra trực quan:
  1. Mở RViz (`./scripts/rviz.sh` với `USE_SIM_TIME=false`), Fixed Frame `map`.
  2. Người đứng ở một điểm đã biết trên bản đồ.
  3. Marker `/hri/humans/markers` phải trùng chân người trong LaserScan, sai ≤ 0.3 m.
- Nếu marker lệch theo **góc** khi robot quay: frame camera bị xoay. Thử `optical_frame_is_body` hoặc kiểm tra URDF.
- Nếu TF báo extrapolation: đồng bộ giờ laptop với robot. Trên cả hai máy: `sudo apt install chrony`, rồi `chronyc tracking`.

### C.4 PER.07 – Vận tốc người (robot thật)

Một người đi thẳng qua trước robot ở tốc độ đều: 4 m đo trước, bấm giờ.

So sánh với `velocity` trong `/hri/humans`:

```bash
ros2 topic echo /hri/humans --field humans
```

Mục tiêu: sai số < 0.15 m/s, hướng lệch < 20°.

### C.5 PER.08 – Giọng nói bằng micro (trên LAPTOP)

TurtleBot 4 không có micro, nên chạy trên laptop dùng micro laptop hoặc micro USB/tai nghe.

```bash
sudo apt install libportaudio2
./scripts/setup_extras.sh --voice                      # vosk + sounddevice + vosk-model-small-vn-0.4
PYTHONPATH=.pydeps /usr/bin/python3 -c "import sounddevice as sd; print(sd.query_devices())"   # tìm số thiết bị micro
ROBOT=1 ./scripts/voice.sh vosk <số>   # hoặc: ros2 run hri_perception voice_command --ros-args -p backend:=vosk -p device:=<số>
ros2 topic echo /hri/voice/heard      # câu nhận dạng được
ros2 topic echo /hri/command          # lệnh đã phân tích
```

Đánh giá:
- 5 lệnh × 10 lần × 2 người (nam/nữ).
- Ghi tỉ lệ đúng và độ trễ: từ lúc nói xong tới lúc có message.
- Nếu môi trường ồn: bật `require_wake_word:=true` ("con sen ...") để giảm kích hoạt nhầm.

Nếu Vosk nghe sai nhiều từ khoá: thêm biến thể vào bảng từ khoá trong `core/commands.py`, rồi chạy lại unit test.

### C.6 PER.09 – Cử chỉ bằng webcam

```bash
./scripts/setup_extras.sh --gesture      # mediapipe (ghim numpy<2)
ls /dev/video*                           # tìm webcam
./scripts/gesture.sh 0                   # cửa sổ debug hiện khung xương tay + nhãn
```
- Dùng camera robot thay webcam: `ros2 run hri_perception gesture_command --ros-args -p source:=ros -p image_topic:=/oakd/rgb/preview/image_raw`.
  - Ảnh preview 250×250 nhỏ, nên chỉ nhận tay trong khoảng ~1.5 m.
- Đánh giá:
  - Mỗi cử chỉ 20 lần, ở 1 m và 2 m, ánh sáng sáng và tối.
  - Ghi ma trận nhầm lẫn và tỉ lệ kích hoạt nhầm khi người làm việc bình thường (không ra hiệu) trong 2 phút.

### C.7 PER.10 – In marker ArUco và hiệu chuẩn camera

1. Sinh và in marker:
   ```bash
   /usr/bin/python3 scripts/make_markers.py --ids 7 --size-cm 15      # -> markers/aruco_6X6_50_id7_15cm.png (300 DPI)
   ```
   - In ở chế độ **Actual size / 100 %**, không "Fit to page". Giữ nguyên viền trắng.
   - Dán phẳng lên hộp, tốt nhất cả 3 mặt như trên sim.
2. **Đo lại** cạnh ô đen bằng thước, ví dụ 14.8 cm. Ghi `marker_size: 0.148` trong `config/robot.yaml`.
   - Đo thêm độ sâu hộp (từ mặt dán marker tới mặt đối diện), ghi vào `box_depth`. Khi đó `/hri/package` là tâm hộp thay vì mặt marker.
   - Sai 1 cm trên 15 cm làm khoảng cách sai khoảng 7 %.
3. Thêm kiện khác bằng id mới: `--ids 7 8 9` và `labels: ['7:jetson', '8:raspberry', '9:arduino']`.
4. Hiệu chuẩn camera: thường **không cần**, vì OAK-D đã có intrinsics lưu sẵn trong `camera_info`. Chỉ cần kiểm tra:
   - Đặt marker cách camera đúng 1.00 m và 2.00 m (đo thước).
   - So với `distance` trong `/hri/package`. Sai > 5 %: kiểm tra lại `marker_size`, rồi mới nghĩ tới hiệu chuẩn.
   - Nếu buộc phải hiệu chuẩn: `ros2 run camera_calibration cameracalibrator --size 8x6 --square 0.025 image:=/oakd/rgb/preview/image_raw` (bàn cờ in sẵn).
5. Kiểm tra:
   ```bash
   ros2 topic echo /hri/package
   ```
   Xem thêm `/hri/aruco/debug_image` trong RViz hoặc `rqt_image_view`.

   Ghi tỉ lệ phát hiện theo khoảng cách (1–4 m) và góc (0–60°).

### C.8 Chạy cả hệ trên robot thật

1. Robot: undock, rồi chạy localization và Nav2 với bản đồ lab. Dùng `../turtlebot4_kit/scripts/run_navigation.sh` hoặc launch của Quân. Đặt *2D Pose Estimate*.
2. Sửa `ros2_ws/src/hri_perception/config/robot.yaml` theo lab thật:
   ```yaml
   web_dashboard:
     ros__parameters:
       user_xy: [x, y]                      # chỗ ngồi người dùng trên bản đồ thật (click Publish Point trong RViz, đọc /clicked_point)
       zones: ['Lab:-1:-2:5:3', 'Kho:5:-2:9:3']   # 'Tên:xmin:ymin:xmax:ymax' để web hiện "kiện ở phòng nào"
   aruco_detector:
     ros__parameters:
       marker_size: 0.148                   # số đo thật
       box_depth: 0.25                      # độ sâu hộp thật theo pháp tuyến mặt dán marker -> /hri/package là tâm hộp
       labels: ['7:jetson']
   ```
   - Sửa xong chạy `./scripts/build.sh`. Symlink-install không cần build lại khi chỉ sửa .py, nhưng yaml trong `share/` thì cần.
3. Laptop:
   ```bash
   ./scripts/05_robot_perception.sh                    # OAK-D + LiDAR -> tracker -> yielding, ArUco, web
   ./scripts/05_robot_perception.sh use_lidar:=false   # nếu LiDAR báo nhầm chân bàn/ghế nhiều
   ROBOT=1 ./scripts/voice.sh vosk                     # terminal khác: micro laptop -> /hri/command
   ROBOT=1 ./scripts/gesture.sh 0                      # terminal khác: webcam laptop -> /hri/command
   ```
   - `ROBOT=1` làm script dùng `robot_env.sh` (Domain 0 + Discovery Server) thay vì env sim.
4. Mở web `http://<IP laptop>:8080` trên điện thoại hoặc laptop cùng mạng.
   - Bấm `find_package jetson` để kiểm tra lệnh tới được FSM của Huy (`ros2 topic echo /hri/command`).

### C.9 Thử Social Yielding với người thật

> **Bản đầy đủ cho thử nghiệm A → B (đường rộng: vòng tránh, đường hẹp: nhường đường):** xem `docs/Thu_nghiem_robot_that.md`, gồm pipeline, bố trí, các bước từ kết nối robot tới phân tích, và script `scripts/06_robot_yield_test.sh`.

1. Bắt đầu bằng `publish_speed_limit:=false` và để robot **đứng yên**. Người đi tới từ nhiều hướng.
   - Xem `/hri/yield_decision` đổi đúng: CONTINUE → AVOID/SLOW_DOWN → YIELD → CLEAR_TO_RESUME.
   - Không được nhấp nháy liên tục: nếu có, tăng `min_dwell`.
2. Robot chạy chậm (`max_vel_x` 0.15 trong Nav2 params của Quân) qua hành lang hẹp có thật.
   - Hoặc dựng hành lang ~1 m bằng bàn hoặc thùng.
   - Một người đi ngược chiều. Lặp lại 5 lần mỗi cấu hình: proposed và baseline.
3. Ghi `ros2 bag record /hri/yield_decision /hri/humans /odom /tf /plan`. Dùng các cột giống `results/summary.csv`:
   - thành công;
   - thời gian;
   - khoảng cách nhỏ nhất (tính từ bag);
   - số lần dừng;
   - thời gian nhường;
   - độ trễ resume.
4. Tham số hay phải chỉnh (trong `config/perception.yaml` hoặc `robot.yaml` mục `yield_decision`):

   | Tham số | Mặc định | Ý nghĩa |
   |---|---|---|
   | `stop_distance` | 0.7 | Dừng an toàn |
   | `conflict_distance` | 1.2 | Ngưỡng xung đột |
   | `yield_distance` | 2.5 | Khoảng cách bắt đầu nhường |
   | `yield_ttca` | 6.0 | Thời gian tới điểm gặp |
   | `robot_width` | 0.36 | TB4 rộng 0.34 m |
   | `wall_margin` | 0.08 | Khoảng hở với tường |
   | `clear_time` | 2.0 | Thời gian đường thông trước khi tiếp tục |
   | `blocked_timeout` | 20 | Thời gian YIELD trước khi báo BLOCKED |

---

## D. Giao tiếp với nhóm

### D.1 Topic và message (`hri_msgs`) – cần thống nhất với Huy (TL.03) và Quân

| Topic | Kiểu | Bên phát → bên nhận |
|---|---|---|
| `/hri/humans` | `TrackedHumanArray`: `id`, `position`, `velocity`, `orientation`, `confidence`, `position_covariance[4]`, `source` | Sang → Quân (costmap/approach), Huy |
| `/hri/command` | `HriCommand`: `intent` ∈ {come_here, find_package, stop, resume, go_home, confirm, cancel}, `target`, `modality` (voice/gesture/web), `confidence`, `raw_text`, `caller_position(_valid)` | Sang (voice/gesture/web) → Huy (FSM TL.03) |
| `/hri/package` | `PackageDetection`: `marker_id`, `label`, `pose` (map), `distance` | Sang → Huy, web |
| `/hri/yield_decision` | `YieldDecision`: `decision` (0 CONTINUE … 5 BLOCKED), `decision_name`, `human_id`, `ttca`, `min_distance`, `free_width`, `speed_limit`, `reason` | Sang → Quân (NAV.05–07), Huy |
| `/hri/yield_wait_pose` | `PoseStamped`: chỗ đứng chờ tránh sang bên (khi YIELD, chỉ phát khi có) | Sang → FSM/NAV |
| `/hri/avoid_path` | `nav_msgs/Path`: 2 điểm lệch làn (khi AVOID, chỉ phát khi có) | Sang → FSM/NAV |
| `/speed_limit` | `nav2_msgs/SpeedLimit` (khi SLOW_DOWN) | Sang → Nav2 controller |
| `/hri/task_status` | `std_msgs/String` `"<TRẠNG_THÁI> \| <chi tiết>"`, vd. `"SEARCHING \| tìm jetson: quét 1/2 (Storage Room)"` | `behavior_manager` (FSM) → web |
| `/hri/fsm_state` | `std_msgs/String`: chỉ tên trạng thái FSM | `behavior_manager` → (log, bag) |

Cần chốt với Huy:
- FSM có xử lý `confirm`/`cancel` không;
- `come_here` dùng `caller_position` (vị trí người gọi từ tracker) hay `user_xy` cố định;
- ai phát `/hri/task_status`.

### D.2 Chia việc Yielding với Quân (NAV.05–07)

- **Sang (đã xong):** quyết định *khi nào và vì sao*. Đầu ra là `YieldDecision` và `SpeedLimit`.
- **Quân:** thực thi *như thế nào* trong Nav2.
  - YIELD/BLOCKED → dừng: huỷ goal hoặc controller trả vận tốc 0. Nếu có `/hri/yield_wait_pose` thì đi tới đó (xem B.8d; `yield_test_driver.py` là bản mẫu đã chạy được, gồm cả các lưu ý về preempt/cancel và xoá costmap).
  - CLEAR_TO_RESUME → gửi lại goal (nếu đã tránh sang bên: cancel goal chỗ chờ, xoá costmap, thêm lại waypoint vừa bỏ).
  - **AVOID → lệch làn:** `yield_decision` đã tính sẵn 2 điểm lệch làn trên `/hri/avoid_path` (B.4). FSM/NAV chỉ cần chèn chúng vào đầu lộ trình còn lại và gửi goal thay thế (preempt, không cancel trước), mỗi người một lần. Bản mẫu: `_on_avoid_path()` trong `yield_test_driver.py` (B.8f).
  - BLOCKED → tìm đường khác hoặc báo FSM.

---

## E. Kiểm thử và sự cố đã biết

```bash
cd ros2_ws/src/hri_perception && PYTHONNOUSERSITE=1 /usr/bin/python3 -m pytest -q test/     # 53 passed
```

| Triệu chứng | Nguyên nhân | Cách xử lý |
|---|---|---|
| `numpy.core.multiarray failed to import` khi import cv2 | numpy 2.x trong `~/.local` | luôn `source scripts/env.sh` (`PYTHONNOUSERSITE=1`); đừng `pip install --user numpy` |
| colcon build lỗi `Python3_EXECUTABLE` / dùng Python 3.11–3.12 | Anaconda trong PATH | `conda deactivate`; `env.sh` đã gỡ conda khỏi PATH |
| `RTPS_TRANSPORT_SHM Error ... open_and_lock_file failed` | file shared-memory sót sau khi kill -9 | `fastdds shm clean` rồi chạy lại |
| Nav2 `Aborting bringup` hoặc bond `CRITICAL FAILURE` | máy quá tải lúc bật | tắt hết, bật lại `02_nav.sh`; `run_experiment.sh` tự thử lại |
| Không thấy người trong Gazebo / log `chưa nhận odometry` | spawn lỗi | xem log `gz_human_mover`; restart `03_perception.sh` |
| AMCL trôi trên sim | tham số gốc TB4 quá lỏng; CPU cao | `02_nav.sh` đã dùng `config/localization_sim.yaml`; kiểm tra bằng `scripts/loc_monitor.py` |
| Robot thật: chỉ thấy `/rosout` | sai IP, Domain hoặc Discovery Server | `source scripts/robot_env.sh <IP>`, `ros2 daemon stop; ros2 daemon start` |

---

## F. Hạn chế đã biết và việc tiếp theo (theo thứ tự ưu tiên)

1. ⬜ Bật NN OAK-D trên robot (C.1), rồi đo PER.05 (C.2).
2. ⬜ Chạy cả hệ trên robot thật (C.8), thử yielding với người (C.9), mỗi cấu hình 5 lượt.
3. ⬜ Sim: chạy mỗi cấu hình ≥ 5 lượt (`RUNS=5 ./scripts/run_experiment.sh ...`), thêm `blocker` / `long_blocker` (BLOCKED) và `direction_change`.
4. ✅ ~~AVOID → lệch làn~~ (B.4, B.8f): sim `wide_headon` 0 lần dừng. Còn: chạy thêm lượt (`RUNS=5`), FSM/NAV thật nhận `/hri/avoid_path` (D.2).
5. ✅ ~~ArUco: cộng nửa cạnh hộp theo pháp tuyến marker~~ (B.5). Trên robot thật nhớ đặt `box_depth`.
6. ✅ ~~Kiểm tra lại AMCL trên sim~~ (B.8b).
7. ✅ ~~Resume sớm khi người còn đang đi tới~~: check "chờ người đi qua" (B.4, B.8c) + unit test.
8. ✅ ~~Kẹt góc cửa hành lang~~: nguyên nhân là resume sớm (B.8b); thử riêng góc tường 8 lượt không kẹt.
9. ✅ ~~Vị trí chờ khi YIELD~~: robot đứng tránh sang bên (B.4, B.8d), khoảng cách nhỏ nhất 1.12–1.30 m.
10. ⬜ Người mô phỏng biết né robot (social force), giống người thật hơn; chưa làm.
