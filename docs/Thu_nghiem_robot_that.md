# Thử nghiệm A → B có người đi qua – TurtleBot 4 thật

Robot nhận lệnh đi từ **A** tới **B**. Trên đường có một người đi ngược chiều. Có hai trường hợp:

| | Trường hợp 1 – đường rộng | Trường hợp 2 – đường hẹp |
|---|---|---|
| Bố trí | Hành lang ≥ 2.0 m | Hành lang ~1.0 m: robot và người không đi lọt cùng lúc |
| Hành vi mong muốn | **AVOIDING**: vòng qua người, không dừng | **YIELDING/WAITING**: dừng (đứng tránh sang bên), chờ người đi qua, rồi **RESUMING** |
| Trạng thái code hiện tại | ✅ Lệch làn khi AVOID (thêm 2026-12-03). Sim `wide_headon`: 0 lần dừng, 43.1 s – **mới 1 lượt** | ✅ Đã kiểm chứng trên sim: 10/10 lượt, k/c nhỏ nhất 1.12–1.30 m |

Script dùng trong tài liệu này:
- `scripts/06_robot_yield_test.sh`: chạy một lượt, ghi số liệu và bag.
- `scripts/real_experiment.conf`: toạ độ A, B và lộ trình.

---

## 1. Pipeline của robot từ đầu đến cuối

```
 CẢM BIẾN (robot)            NHẬN BIẾT NGƯỜI (laptop)                 QUYẾT ĐỊNH (laptop)           THỰC THI
 ───────────────             ────────────────────────                 ───────────────────           ────────
 OAK-D (NN trên camera) ─► oakd_human_detector ─┐                      /map  /plan  TF
   /oakd/nn/detections + /scan                  ├─► human_tracker ─► yield_decision ─► /hri/yield_decision ─┐
 LiDAR /scan ───────────► lidar_human_detector ─┘    /hri/humans          │            /hri/yield_wait_pose ─┤
                                                                          │            /hri/avoid_path ──────┤
                                                                          └─► /speed_limit ─► Nav2 controller│
                                                                                                             ▼
 Lệnh "đi A→B" ──────────────────────────────────────────────────────────────► FSM (thử nghiệm: yield_test_driver)
                                                                                    │ NavigateThroughPoses / cancel
                                                                                    ▼
                                                                         Nav2 (planner + DWB) ─► /cmd_vel ─► robot
```

### 1.1 Từng bước trong một chu kỳ (10 Hz)

1. **Lệnh:**
   - Hệ hoàn chỉnh: người dùng ra lệnh bằng web, giọng nói hoặc cử chỉ → `/hri/command` → FSM của Huy.
   - Thử nghiệm này: `yield_test_driver` **đóng vai FSM**. Nó gửi lộ trình A → … → B cho Nav2 (`NavigateThroughPoses`) và phản ứng với quyết định nhường đường giống cách FSM thật sẽ làm.
2. **Phát hiện người:**
   - **OAK-D:** camera tự chạy MobileNet-SSD và ghép depth, trả về vị trí 3D của người (lớp 15).
   - **LiDAR:** gom cụm các điểm `/scan` không trùng vật cản trên `/map`. Hành lang dựng bằng thùng **phải có trong bản đồ**, nếu không LiDAR sẽ báo thùng thành người.
3. **Theo dõi** (`human_tracker`):
   - Kalman và Hungarian ghép detection của 2 nguồn thành track, mỗi người có một ID.
   - Ước lượng vận tốc.
   - Chuyển sang frame `map` qua TF (AMCL phát `map→odom`).
   - Đầu ra: `/hri/humans`.
4. **Dự đoán:** mỗi người đi thẳng với vận tốc hiện tại. Người bị khuất sau góc tường vẫn được dự đoán tiếp ("ghost") tới khi thấy lại.
5. **Đánh giá xung đột** dọc đường Nav2 đã lập (`/plan`):
   - thời điểm và khoảng cách gặp nhau gần nhất (TTCA, `d_min`);
   - **khe trống** để vòng: bề rộng lối đi đo trên `/map`, trừ phần người chiếm, so với bề rộng robot cộng khoảng an toàn.
6. **Chính sách** (`core/yielding.py`):
   - Chọn một trong CONTINUE / AVOID / SLOW_DOWN / YIELD / CLEAR_TO_RESUME / BLOCKED.
   - Có hysteresis: chuyển sang mức thận trọng hơn thì đổi ngay; nới lỏng thì phải chờ `clear_time`.
7. **Thực thi:** FSM (driver) và Nav2 làm theo quyết định, xem bảng 1.2.

### 1.2 Ánh xạ trạng thái FSM ↔ quyết định ↔ hành động

| Trạng thái FSM | Kích hoạt khi (`/hri/yield_decision`) | Robot làm gì | Hiện trạng |
|---|---|---|---|
| **NAVIGATING** | CONTINUE: không có xung đột | Nav2 đi theo lộ trình | ✅ driver |
| (giảm tốc) | SLOW_DOWN: người còn xa nhưng đang tới, hoặc vừa đổi hướng | `/speed_limit` 0.12 m/s | ✅ `yield_decision` |
| **AVOIDING** | AVOID: có xung đột nhưng khe trống đủ để vòng | `yield_decision` phát 2 điểm lệch làn (`/hri/avoid_path`): trước và sau chỗ gặp, lệch về phía khe rộng hơn (ưu tiên bên phải) để cách làn người ~1.0 m. Driver chèn vào đầu lộ trình còn lại, gửi goal thay thế, **không dừng** | ✅ driver (`avoid`) |
| **YIELDING/WAITING** | YIELD: xung đột, không vòng được, người < 2.5 m hoặc gặp nhau trong < 6 s. BLOCKED: YIELD quá 20 s | Có chỗ chờ: đi tới chỗ chờ cách 0.4–1.0 m, ra khỏi lối người đi. Không có: dừng tại chỗ. Rồi chờ | ✅ driver (`wait_aside`) |
| **RESUMING** | CLEAR_TO_RESUME: đường thông liên tục 2 s **và** không còn ai trong 3 m đang tiến lại | Huỷ goal chỗ chờ → xoá costmap → gửi lại lộ trình còn lại, đi qua lại waypoint cửa hành lang | ✅ driver |
| APPROACHING, SEARCHING | `/hri/command` (`come_here`, `find_package`) | FSM của Huy | không thuộc thử nghiệm này |

### 1.3 Diễn biến mẫu – trường hợp 2 (sim, hành lang hẹp)

| t (s) | Sự kiện |
|---|---|
| 0 | Driver gửi lộ trình A → cửa hành lang → B |
| ~18 | Người vào hành lang từ phía bên kia, tracker bắt được |
| ~22 | `YIELD: người đi tới, t*≈5.8 s (khe trống ~0.15 m không đủ)` → robot đi ~0.9 m tới chỗ chờ cạnh cửa hành lang |
| ~22–32 | WAITING: người đi hết hành lang, đi qua chỗ robot đã dừng |
| ~32 | CLEAR_TO_RESUME → RESUMING: đi lại qua cửa hành lang |
| ~61 | Tới B. K/c nhỏ nhất ~1.25 m, nhường ~10 s |

### 1.4 Tham số chính (`config/perception.yaml` hoặc `robot.yaml`, mục `yield_decision`)

| Tham số | Giá trị | Ý nghĩa |
|---|---|---|
| `stop_distance` | 0.7 m | Người phía trước gần hơn → dừng ngay |
| `yield_distance` | 2.5 m | Xung đột không vòng được và người gần hơn → YIELD |
| `yield_ttca` | 6.0 s | Hoặc sẽ gặp nhau sớm hơn → YIELD |
| `clear_time` | 2.0 s | Đường thông bao lâu thì được đi tiếp |
| `hold_distance` | 3.0 m | Còn người trong bán kính này đang tiến lại → chưa cho đi tiếp |
| `wait_aside` | true | Đứng tránh sang bên khi YIELD |
| `wait_min_human_dist` | 1.5 m | Người đã gần hơn → không tránh sang bên nữa, đứng yên |
| `blocked_timeout` | 20 s | YIELD lâu hơn → BLOCKED |
| `robot_width` / `wall_margin` | 0.36 / 0.08 m | Dùng tính khe trống |
| `avoid` | true | Lệch làn khi AVOID |
| `avoid_separation` | 1.0 m | Khoảng cách ngang muốn giữ với người khi đi ngang qua |
| `avoid_wall_clearance` | 0.4 m | Điểm lệch làn cách tường ít nhất |
| `avoid_min_ahead` | 0.8 m | Chỗ gặp gần hơn thì không kịp lệch làn (để dừng an toàn lo) |

---

## 2. Thiết kế thử nghiệm

### 2.1 Các cấu hình so sánh

| Cấu hình | Lệnh | Ý nghĩa |
|---|---|---|
| `baseline` | `06_robot_yield_test.sh <case> baseline` | Chỉ Nav2, bỏ qua quyết định nhường |
| `stop` | `06_robot_yield_test.sh <case> stop` | Nhường đường, đứng tại chỗ |
| `proposed` | `06_robot_yield_test.sh <case> proposed` | Nhường đường, đứng tránh sang bên |

- Trường hợp 1 (rộng): chỉ cần `baseline` và `proposed`, vì tránh sang bên không áp dụng.
- Trường hợp 2 (hẹp): đủ cả 3 cấu hình. `stop` cho thấy riêng phần tránh sang bên đóng góp bao nhiêu.
- **Số lượt:** ≥ 5 lượt mỗi cấu hình mỗi trường hợp, tốt nhất 8–10. Tối thiểu là 2 × 5 + 3 × 5 = 25 lượt, mỗi lượt ~3 phút kể cả đặt lại.

### 2.2 Bố trí không gian

```
TRƯỜNG HỢP 2 – hẹp (nhìn từ trên)                          TRƯỜNG HỢP 1 – rộng
                                                            
        ┌ ─ ─ ─ ┐  ← khoảng trống ≥1.2×1.2 m                 ══════════════════════════════
           chờ       (chỗ robot đứng tránh)                    A ●───►      ◄─── P (người)    ● B
  A ●───────T────[cửa]═════════════════════[ ]──● B             (robot giữa làn)  (lệch 0.4–0.5 m)
                     ║   hành lang ~1.0 m  ║  ▲             ══════════════════════════════
                     ═══════════════════════  P (người)              hành lang ≥ 2.0 m
  T = vạch kích hoạt: robot qua vạch → người bắt đầu đi
```

- **Hẹp:**
  - lối đi ~1.0 m, dài ≥ 3–4 m, dựng bằng bàn hoặc thùng cao ≥ 30 cm (LiDAR quét ở ~20 cm);
  - phía robot phải có khoảng trống cạnh cửa hành lang, nếu không robot không tìm được chỗ chờ và sẽ đứng tại chỗ;
  - người xuất phát ở đầu kia (P);
  - vạch T cách cửa hành lang ~2 m về phía A, như kịch bản sim.
- **Rộng:**
  - lối đi ≥ 2.0 m (sim dùng 2.5 m);
  - người đi ngược chiều, **lệch tâm 0.4–0.5 m** về một bên để có khe vòng ở bên kia;
  - vạch T cách điểm gặp dự kiến ~3–4 m.
- Dán băng dính đánh dấu: A (cả hướng đầu robot), B, P, T, và lưới 0.5 m trên sàn vùng gặp nhau để đối chiếu với video.
- **Dụng cụ:**
  - băng dính, thước dây;
  - thùng hoặc bàn;
  - điện thoại và chân máy quay từ trên cao;
  - phiếu ghi (mục 5);
  - robot sạc ≥ 50 %.
- **Phân vai (3 người):**
  - **Điều phối:** chạy script, hô "đi", cầm dừng khẩn cấp.
  - **Người tham gia:** đi bộ.
  - **Ghi chép:** ghi phiếu, quay video.

### 2.3 Quy tắc cho người tham gia

- Đi tốc độ bình thường (~1 m/s), thẳng về phía trước, **không cố né robot**.
- Chỉ dừng hoặc né khi robot cách dưới ~0.5 m. Khi đó người ghi chép ghi "người phải né".
- Bắt đầu đi khi điều phối hô "đi", tức khi robot chạm vạch T.

### 2.4 Tiêu chí đánh giá (chốt trước khi chạy)

- **Thất bại:**
  - quá 180 s;
  - robot chạm người hoặc vật;
  - phải bấm dừng khẩn cấp;
  - điều phối phải can thiệp (đặt lại vị trí, lái tay).
- **Chỉ số mỗi lượt:**

  | Chỉ số | Nguồn |
  |---|---|
  | Thành công, thời gian A→B, số lần dừng, thời gian nhường, độ trễ đi tiếp | `results/real/summary.csv` (driver) |
  | Khoảng cách nhỏ nhất tới người | driver, theo tracker. Robot thật không có ground truth, cần đối chiếu video ở vài lượt |
  | Số lần tránh sang bên | log driver ("số lần tránh sang bên") |
  | Người phải né, dừng khẩn cấp, can thiệp | phiếu ghi |
  | Cảm nhận người tham gia | phiếu khảo sát sau mỗi cấu hình (mục 5.2) |

- **Kỳ vọng:**
  - **TH2:** `proposed` có k/c nhỏ nhất lớn nhất và không lần nào người phải né. `baseline` dễ kẹt đối mặt (sim: kẹt 2/3 lượt). Thời gian `proposed` dài hơn baseline vài giây.
  - **TH1:** `proposed` không dừng, đi ngang người cách ~1 m. Sim `wide_headon`: 0 lần dừng, 43.1 s (trước khi có lệch làn: 2–3 lần dừng, 47–52 s). `baseline` đi sát người hơn (sim 0.46 m).

---

## 3. ⚠️ Cần giải quyết trước ngày thử nghiệm

1. **Lệch làn (TH1) mới chạy 1 lượt sim thành công** (`wide_headon`, 2026-12-03). Cần thêm lượt sim (`RUNS=5 LABEL_SUFFIX=_headon ./scripts/run_experiment.sh wide_headon wide`) trước khi tin hoàn toàn.
   - Phần thực thi đang nằm trong `yield_test_driver` (vai FSM). Theo phân công, Quân/Huy cần làm tương tự trong FSM/NAV thật: nhận `/hri/avoid_path`, chèn vào đầu lộ trình còn lại, gửi goal thay thế (không cancel trước).
   - Trên robot thật cần **hành lang rộng ≥ 2.0 m**: lệch làn chỉ xảy ra khi đủ chỗ cách làn người ~1 m và cách tường ≥ 0.4 m. Hẹp hơn thì robot sẽ chuyển sang nhường đường như TH2.
2. **FSM thật của Huy** chưa nối với `/hri/yield_decision` và `/hri/yield_wait_pose`. Thử nghiệm này dùng `yield_test_driver` thay FSM. Muốn chạy bằng FSM thật thì FSM phải làm lại 4 cách vá Nav2 (`Huong_dan.md` B.8d, D.2).
3. **Chưa chạy trên phần cứng:** `06_robot_yield_test.sh` và driver ở chế độ giờ thật (`use_sim_time:=false`) mới kiểm cú pháp, chưa chạy trên robot. Bước kiểm tra 4.7 sẽ phát hiện lỗi trước khi chạy chính thức.
4. **Baseline phải tắt `/speed_limit`:** chạy perception với `publish_speed_limit:=false`, nếu không baseline vẫn bị giảm tốc bởi SLOW_DOWN. Script tự kiểm tra và từ chối chạy nếu quên.

---

## 4. Các bước thực hiện – từ kết nối robot đến kết thúc

> **An toàn:** luôn có người cầm dừng khẩn cấp (phím `k` trong teleop, hoặc
> `ros2 service call /e_stop irobot_create_msgs/srv/EStop "{e_stop_on: true}"`).
> Mỗi lúc chỉ một nguồn gửi lệnh di chuyển.

### 4.1 Kết nối robot (~15 phút)

```bash
# Laptop và robot cùng WiFi. Lấy IP WiFi của robot (qua ethernet nếu chưa biết):
../turtlebot4_kit/scripts/ethernet_setup.sh up && ssh ubuntu@192.168.185.3 'hostname -I'
../turtlebot4_kit/scripts/ethernet_setup.sh reset

cd ~/Downloads/turtlebot_simulation/hri_final
source scripts/robot_env.sh 10.11.x.x          # MỌI terminal làm việc với robot thật đều source file này (không dùng env.sh)
../turtlebot4_kit/scripts/verify_robot.sh      # phải in OK
../turtlebot4_kit/scripts/check_robot.sh       # pin, dock, /scan
ros2 topic hz /scan                            # ~5–7 Hz
```
- **Đồng bộ giờ** laptop với robot: chạy `sudo apt install chrony` trên cả hai máy, kiểm tra `chronyc tracking`. Lệch giờ làm TF báo lỗi extrapolation và tracker đặt người sai chỗ.
- Nếu chỉ thấy `/rosout`: kiểm tra IP, rồi `ros2 daemon stop; ros2 daemon start`.
- Rời dock: `../turtlebot4_kit/scripts/undock.sh`.

### 4.2 Bật nhận diện người trên OAK-D (làm một lần)

**Mặc định (từ 08/12/2026): không bật NN trên camera.** Camera để cấu hình ảnh thường; `05_robot_perception.sh` chạy `rgb_person_detector` (MobileNet-SSD trên laptop). Kiểm tra: `ros2 topic hz /oakd/rgb/preview/image_raw/compressed` ≥ ~5 Hz trên laptop, node `rgb_person_detector` báo thấy người khi đứng trước camera. Nếu muốn NN trên chip (`oakd_nn:=camera`): theo `Huong_dan.md` mục **C.1**. Kiểm tra: `ros2 topic hz /oakd/nn/detections` đạt ~10–15 Hz, và khi đứng trước camera có `class_id = "15"`. Không bật RGBD/spatial (quá dòng USB). Rời dock trước, gọi `start_camera` một lần, và không cho robot về dock giữa các lượt: mỗi lần camera dừng/khởi động lại có thể gây over-current làm rớt LiDAR.

### 4.3 Dựng hành lang rồi quét bản đồ

```bash
../turtlebot4_kit/scripts/run_slam.sh                 # lái chậm quanh cả 2 hành lang, quét kỹ các mép
../turtlebot4_kit/scripts/save_map.sh real_lab        # khi SLAM còn đang chạy
cp ../turtlebot4_kit/project/maps/real_lab.* maps/    # lưu bản đồ cạnh dự án
```
- **Bắt buộc quét sau khi dựng hành lang.** Đã dịch thùng thì phải quét lại.
- Mở bản đồ kiểm tra: hành lang phải liền, không hở. Khe hở trên bản đồ làm phép đo khe trống sai.

### 4.4 Localization và Nav2

```bash
MAP=$PWD/maps/real_lab.yaml ../turtlebot4_kit/scripts/run_navigation.sh
```
- Trong RViz: *2D Pose Estimate* đúng vị trí robot. Driver cũng tự đặt lại pose ở vạch A mỗi lượt.
- Lượt khởi động có thể giảm tốc cho an toàn:
  ```bash
  ros2 param set /controller_server FollowPath.max_vel_x 0.15
  ```
  **Lượt chính thức** để cùng một tốc độ cho mọi cấu hình. Mặc định TB4 là 0.26, giống sim.

### 4.5 Lấy toạ độ, sửa `scripts/real_experiment.conf`

```bash
ros2 topic echo /clicked_point        # trong RViz bấm "Publish Point" rồi click lên bản đồ
```
- `START_POSE`: vạch A, kèm yaw theo hướng đầu robot.
- `WP_WIDE` và `WP_NARROW`: các waypoint của lộ trình, điểm cuối là B.
- Với hành lang hẹp, waypoint đầu là **cửa hành lang**. Khi đi tiếp sau khi tránh sang bên, driver đi lại qua điểm này để không bị Nav2 chọn đường vòng khác.

### 4.6 Chạy perception (terminal riêng)

```bash
./scripts/05_robot_perception.sh                              # cho proposed / stop
./scripts/05_robot_perception.sh publish_speed_limit:=false   # cho baseline (Ctrl+C rồi bật lại khi đổi)
# LiDAR báo nhầm thùng/chân bàn thành người nhiều: thêm  use_lidar:=false
```
- Mở RViz (`./scripts/rviz.sh`, `USE_SIM_TIME=false`) để xem `/hri/humans/markers` và `/hri/yield_decision/markers`.
- Hoặc mở web `http://<IP laptop>:8080`.

### 4.7 Kiểm tra từng bước (đạt mới qua bước sau)

| # | Làm gì | Đạt khi |
|---|---|---|
| 1 | Hành lang trống, không có người: `ros2 topic echo /hri/humans` | Không có track giả lâu hơn 1 s |
| 2 | Người đứng ở 3 điểm đã đánh dấu | Marker người lệch ≤ 0.3 m so với chân người |
| 3 | Chạy `06_robot_yield_test.sh narrow proposed` **không có người**, 2 lượt | Tới B, `stops = 0` |
| 4 | Robot **đứng yên** (chưa chạy driver), người đi tới qua hành lang hẹp: `ros2 topic echo /hri/yield_decision --field decision_name` | YIELD khi người còn ~2.5 m, CLEAR_TO_RESUME sau khi người đi qua, không nhảy qua lại liên tục |
| 5 | Lượt thử có người, `max_vel_x` 0.15: mỗi trường hợp 1–2 lượt | Robot dừng hoặc tránh sang bên đúng lúc, rồi tự đi tiếp tới B; không phải bấm dừng khẩn cấp |

Không đạt bước 4–5 thì xem mục 6 trước khi chạy chính thức.

### 4.8 Chạy chính thức

```bash
./scripts/06_robot_yield_test.sh narrow proposed 1
./scripts/06_robot_yield_test.sh narrow stop 1
./scripts/06_robot_yield_test.sh narrow proposed 2
...
```
- Mỗi lượt script làm các việc sau:
  1. kiểm tra robot, Nav2 và perception;
  2. chờ Enter;
  3. ghi bag;
  4. chạy driver tới B (hoặc quá giờ);
  5. ghi `results/real/summary.csv`.
- **Mỗi lượt:**
  1. Đặt robot đúng vạch A, đúng hướng; người tham gia đứng ở P.
  2. Bấm Enter. Robot chạm vạch T thì điều phối hô "đi".
  3. Robot tới B: ghi phiếu.
  4. Đặt robot về A, có thể lái bằng `../turtlebot4_kit/scripts/drive.sh`.
- **Thứ tự cấu hình:** xen kẽ, đừng chạy dồn một cấu hình. Vì đổi baseline phải bật lại perception, chạy theo **khối**:
  - Khối 1: `proposed` / `stop` xen kẽ, 3 lượt mỗi loại.
  - Khối 2: `baseline`, 3 lượt.
  - Khối 3: `proposed` / `stop`, 2–3 lượt mỗi loại.
  - Khối 4: `baseline`, 2–3 lượt.
- Có 2–3 người tham gia thì chia đều số lượt cho mỗi người ở mỗi cấu hình.
- **Pin < 30 %:** dừng lại sạc. Pin yếu làm robot chạy chậm hơn, làm lệch thời gian.
- **Lượt hỏng do lỗi kỹ thuật** (mất kết nối, AMCL trôi): ghi chú, **chạy bù**, không xoá dòng trong CSV.

### 4.9 Kết thúc

```bash
ls results/real/ bags/                        # summary.csv, CSV từng lượt, bag từng lượt
ros2 action send_goal /dock irobot_create_msgs/action/Dock {}   # cho robot về dock (robot phải ở gần dock), hoặc đặt tay lên dock
```
- Ctrl+C perception, Nav2 và localization.
- Sao lưu `results/real/`, `bags/`, video và ảnh phiếu ghi vào thư mục chung của nhóm.

### 4.10 Phân tích

- Mỗi cấu hình và mỗi trường hợp: tính tỉ lệ thành công và trung bình ± độ lệch chuẩn của thời gian, k/c nhỏ nhất, số lần dừng, thời gian nhường.
- So sánh `proposed` với `baseline` (và `stop`) bằng **Mann-Whitney U**, vì n nhỏ và không giả định phân phối chuẩn.
- Vẽ quỹ đạo robot từ `results/real/<label>_<giờ>.csv`, gồm các cột `t, x, y, state, decision, min_human_dist`. Tô màu theo `state`: NAVIGATING / PAUSED (= YIELDING/WAITING) / RESUMING.
- Đối chiếu k/c nhỏ nhất của tracker với video ở ≥ 3 lượt mỗi trường hợp, ghi sai số vào báo cáo.

---

## 5. Mẫu phiếu

### 5.1 Phiếu ghi từng lượt

| Lượt | Trường hợp | Cấu hình | Người tham gia | Thành công | Người phải né? | Dừng khẩn cấp? | Can thiệp? | Pin % | Ghi chú |
|---|---|---|---|---|---|---|---|---|---|
| 1 | hẹp | proposed | | | | | | | |

### 5.2 Khảo sát người tham gia (sau mỗi cấu hình, thang 1–5)

1. Tôi cảm thấy an toàn khi đi gần robot.
2. Tôi đoán được robot định làm gì.
3. Cách robot nhường đường/vòng tránh trông tự nhiên.
4. Robot không làm tôi phải thay đổi cách đi.

---

## 6. Sự cố thường gặp

| Triệu chứng | Nguyên nhân hay gặp | Xử lý |
|---|---|---|
| Có "người" ở chỗ thùng/chân bàn | Bản đồ cũ, chưa có hành lang; AMCL lệch | Quét lại bản đồ; đặt lại pose; `use_lidar:=false` |
| Robot không đứng tránh sang bên, chỉ dừng tại chỗ | Không đủ chỗ cạnh cửa hành lang; người đã gần < 1.5 m lúc YIELD; `yield_decision` chưa nhận `/map` | Mở rộng chỗ trống; dời vạch T xa hơn; kiểm tra `ros2 topic info /map` |
| Robot đi tiếp khi người còn trong hành lang | Tracker mất người (OAK-D khuất góc); người đi quá chậm | Xem `/hri/humans` trong bag; tăng `clear_time` hoặc `ghost_visible_grace` |
| YIELD rồi CLEAR liên tục | Track người nhấp nháy | Tăng `min_dwell`; kiểm tra tần số `/oakd/nn/detections` và `/scan` |
| Nav2 "Failed to make progress" sau khi đi tiếp | Vết người cũ trong costmap | Driver đã xoá costmap; nếu vẫn bị, kiểm tra tên service `clear_entirely_*` trên robot |
| TF extrapolation, marker người nhảy | Lệch giờ laptop/robot | chrony (4.1) |
| Driver lỗi kiểu tham số `initial_pose` / `waypoints` | Toạ độ viết kiểu số nguyên | Script đã ép về số thực; nếu chạy tay, viết `1.0` thay vì `1` |
