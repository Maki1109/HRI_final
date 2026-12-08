# Việc còn lại – toàn bộ dự án (một người làm)

Đề tài: **Context-Adaptive Human Approaching and Yielding for Multimodal HRI on TurtleBot 4**.
Cập nhật: 2026-12-05. Đối chiếu với `Kế hoạch triển khai dự án.pdf` (task TL.xx của Huy, NAV.xx của Quân, PER.xx của Sang).

Ký hiệu:
- ✅ xong · 🟡 xong một phần · ⬜ chưa làm
- **P0** bắt buộc · **P1** nên có · **P2** nếu còn thời gian
- Ước lượng tính bằng **ngày công** của một người.

Tài liệu liên quan:
- `docs/Huong_dan.md`: cách chạy phần đã có, mục C cho robot thật.
- `docs/Thu_nghiem_robot_that.md`: thử nghiệm A→B (vòng tránh / nhường đường).

---

## 0. Hiện trạng

### 0.1 Đã có trong repo `hri_final`

| Phần | Task gốc | Trạng thái | Ghi chú |
|---|---|---|---|
| Sim Gazebo `hri_lab`, người di chuyển, kịch bản | PER.01–02 | ✅ | `core/scenarios.py`: narrow, wide_headon, crossing, blocker, direction_change, near_package, full_demo… |
| Phát hiện, theo dõi, vị trí, vận tốc người | PER.03–07, NAV.05 | ✅ sim / 🟡 thật | LiDAR + OAK-D → `human_tracker` → `/hri/humans`. Robot thật: chưa bật NN OAK-D, chưa đo |
| Dự đoán, xung đột, chính sách nhường đường | NAV.05–08, P4.1–4.3 | ✅ | `core/yielding.py`, `yield_decision`. Gồm đứng tránh sang bên và lệch làn khi AVOID |
| **Behavior Manager (FSM) + task memory** | TL.06–07 | ✅ sim (2026-12-08) | `core/fsm.py` + `behavior_manager`, xem `docs/FSM.md`. Hẹp 3/3, rộng 7/8 lượt (1 lượt Nav2 treo) |
| Lệnh giọng nói, cử chỉ | PER.08–09 | ✅ code / 🟡 thật | Chưa thử micro, webcam |
| ArUco tìm kiện | PER.10 | ✅ sim / 🟡 thật | Chưa in marker, chưa đo |
| Web App | PER.11 | ✅ sim | Đọc `/hri/task_status`, FSM đã phát (chưa kiểm hiển thị) |
| Thử nghiệm sim proposed vs Standard Nav2 | một phần TL.10 | 🟡 | Hẹp 10 lượt; rộng `wide_headon` mới 1 lượt |
| Unit test | — | ✅ | 90/90 (2026-12-08) |

### 0.2 Chưa có

| Phần | Task gốc | Ghi chú |
|---|---|---|
| **Social Approaching** (chọn goal tiếp cận) | TL.04–05 | Một trong 2 bài toán trọng tâm |
| **Tìm kiện theo khu vực** (đi các điểm quan sát, quay quét) | một phần TL.07–08 | |
| **Chọn vị trí an toàn khi có người gần kiện** | TL.08 | P1 |
| **Social Costmap** | NAV.04, phần của Sang | Cần cho phương pháp thứ 2 khi so sánh |
| **Collision Monitor** | NAV.09 | Lớp an toàn độc lập |
| Tín hiệu robot (âm thanh, LED) | GĐ2, GĐ3 | "Đã nhận lệnh", "xin nhường đường" |
| CoHAN-Nav2 | NAV.03 | P2 |
| Repo GitHub, quản lý phiên bản | TL.02 | `hri_final` hiện **chưa có git** |
| Toàn bộ phần chạy trên robot thật | NAV.02, PER.03–11, thử nghiệm | |
| Báo cáo, video demo, slide | — | |

---

## 1. Việc cần chốt trước (nửa ngày)

| # | Quyết định | Khuyến nghị |
|---|---|---|
| 1.1 | **Hạn nộp và thời gian còn lại** | Xếp lịch theo mục 8. Nếu < 3 tuần: bỏ P1/P2, rút Social Costmap thành bản đơn giản |
| 1.2 | **So sánh 3 hay 2 phương pháp** | Giữ 3 như kế hoạch (Standard Nav2 / Nav2 + Social Costmap / Proposed), vì đây là phần kết quả chính. Social Costmap bản đơn giản mất ~2 ngày (mục 3.6) |
| 1.3 | **CoHAN-Nav2 (NAV.03)** | Không chạy. Chỉ trích dẫn ở phần Related Work (nặng, khó build trên Humble, không bắt buộc) |
| 1.4 | **Nguồn phát hiện người trên robot thật** | LiDAR trước (đã kiểm chứng trên sim). OAK-D thêm sau nếu kịp |
| 1.5 | **Có dùng lại code của Huy / Quân không** | Nếu lấy được repo COHAY (đang private), xem có phần FSM / approach dùng được không. Nếu không, làm mới theo mục 3 |
| 1.6 | **Phạm vi demo cuối** | Bắt buộc: gọi robot (nút web hoặc giọng nói) → tiếp cận → giao nhiệm vụ "tìm jetson" → gặp người (tránh / nhường) → đi tiếp → thấy kiện → báo lên web |

---

## 2. Nền tảng dự án

| ID | Việc | Đầu ra / tiêu chí xong | Ưu tiên | Công |
|---|---|---|---|---|
| 2.1 | `git init`, `.gitignore` (bỏ `build/ install/ log/ results/logs/ bags/ .pydeps/`), commit hiện trạng, đẩy lên GitHub **private** (TL.02) | Có repo; mỗi tính năng một commit | P0 | 0.5 |
| 2.2 | Cập nhật bảng interface (`Huong_dan.md` D.1) cho các topic mới của FSM: `/hri/task_status`, tín hiệu, `/social_costmap` | Bảng đầy đủ topic / kiểu / bên phát / bên nhận (TL.03) | P0 | 0.25 |
| 2.3 | Vẽ kiến trúc tổng thể và sơ đồ FSM (dùng lại cho báo cáo) (TL.01) | 2 hình trong `docs/figures/` | P0 | 0.5 |

---

## 3. Phát triển trên sim

### 3.1 Behavior Manager – FSM (TL.06) – **P0** – ✅ XONG trên sim (2026-12-08)

> **Đã làm:** `core/fsm.py`, `behavior_manager.py`, `test/test_fsm.py` (20 test), `docs/FSM.md` (trạng thái, bảng chuyển, lệnh, tham số).
> Thí nghiệm: `USE_FSM=1 ./scripts/run_experiment.sh ...` (driver chỉ gửi `go_to` và đo; nhãn `fsm_...`). Robot thật: `USE_FSM=1 ./scripts/06_robot_yield_test.sh ...`.
> Kết quả sim (FSM):
> - hẹp 3/3 thành công, 61–63 s, cách người gần nhất 0.95–1.31 m, tránh sang bên 1 lần, tương đương driver;
> - `wide_headon` 7/8 thành công, ~46–48 s, cách người ≥ 0.70 m. Lượt hỏng là do planner Nav2 treo khi máy quá tải. Mỗi lượt thường có 1 lần dừng ngắn ~2.3 s; lượt tốt nhất của driver là 43 s, 0 lần dừng.
>
> Lỗi tìm ra khi tích hợp, đã sửa và có unit test:
> - lệch làn đi vào làn người khi `/plan` cong;
> - điểm lệch làn ở phía sau robot;
> - lệch làn thừa khi tracker đổi ID hoặc `human_id` = 0;
> - Nav2 treo thì gửi lại goal sau 30 s.
>
> **Còn:**
> - giảm lần dừng ngắn ở hành lang rộng: chỉnh `stop_distance` / `avoid_separation`, mục 3.10a;
> - kiểm `/hri/task_status` trên web;
> - tình huống `stop`/`resume` trên sim.
>
> Phần dưới đây là kế hoạch ban đầu, giữ lại để tham chiếu.


Node mới `behavior_manager`. Tách lõi không phụ thuộc ROS (`core/fsm.py`) giống `core/yielding.py`, để viết unit test.

**Trạng thái:** IDLE · APPROACHING · WAITING_TASK · NAVIGATING/SEARCHING · AVOIDING · YIELDING/WAITING · RESUMING · SELECTING_SAFE_GOAL · REPORTING · BLOCKED · RETURNING (go_home).

**Đầu vào:**
- `/hri/command`: come_here, find_package, stop, resume, cancel, confirm, go_home;
- `/hri/yield_decision`, `/hri/yield_wait_pose`, `/hri/avoid_path`;
- `/hri/package`, `/hri/humans`.

**Đầu ra:**
- action Nav2 (`NavigateThroughPoses`, `NavigateToPose`, `Spin`, `Undock`);
- `/hri/task_status` (String, web đang đọc);
- tín hiệu (mục 3.8).

Việc cụ thể:
1. **Bảng chuyển trạng thái:** sự kiện → trạng thái mới → hành động. Ghi vào `docs/` và dùng làm hình FSM.
2. **Chuyển phần Nav2 từ `yield_test_driver.py` sang** (đã kiểm chứng trên sim):
   - YIELD: có chỗ chờ thì gửi goal chỗ chờ **thay thế** (preempt), không cancel trước; không có chỗ chờ sau 0.25 s thì cancel.
   - CLEAR_TO_RESUME sau khi đã tránh sang bên: cancel goal chỗ chờ → xoá 2 costmap → gửi lại lộ trình, thêm lại waypoint vừa bỏ.
   - AVOID: chèn `/hri/avoid_path` vào đầu lộ trình còn lại, preempt, mỗi người một lần.
   - Nav2 báo succeeded mà robot còn xa đích > 0.5 m thì gửi lại. Abort thì lùi 0.2 m rồi gửi lại. Undock treo thì gửi lại.
3. **Lệnh ưu tiên:**
   - `stop` → dừng ngay (cancel), giữ nhiệm vụ;
   - `resume` → tiếp tục;
   - `cancel` → bỏ nhiệm vụ;
   - BLOCKED quá lâu → báo lên web và phát tín hiệu xin nhường đường.
4. **Phát `/hri/task_status`** dạng `"<STATE> | <mô tả>"`, ví dụ `"SEARCHING jetson – khu Storage (2/3)"`.
5. **Unit test:** chuỗi sự kiện → chuỗi trạng thái (≥ 10 test).
6. **Thay `yield_test_driver` bằng FSM trong `run_experiment.sh`**, hoặc thêm chế độ chạy FSM. Chạy lại narrow và wide_headon, đối chiếu với kết quả của driver.

**Xong khi:** narrow và wide_headon chạy bằng FSM cho kết quả tương đương driver (`Huong_dan.md` B.8d, B.8f); unit test pass.

### 3.2 Task Management & Resuming (TL.07) – **P0, ~1.5 ngày**

- **Bộ nhớ nhiệm vụ:**
  - loại (approach / find_package / go_home);
  - mục tiêu (`target`);
  - danh sách khu vực tìm và khu đã quét xong;
  - waypoint hiện tại, thời điểm bắt đầu.
- **RESUMING:** sau YIELD / AVOID / `stop`→`resume`, tiếp tục đúng khu và điểm quan sát đang dở, không bắt đầu lại.
- **Ghi log sự kiện nhiệm vụ** (CSV) để đo thời gian khôi phục.
- **Test:** nhường đường giữa lúc tìm → đi tiếp đúng khu; `stop` / `resume` bằng lệnh.

### 3.3 Social Approaching (TL.04–05) – **P0, ~3 ngày**

1. **(Tuỳ chọn, 0.5 ngày)** Đọc paper và repo `social_navigation2_WAF` (proxemic zones) để có cơ sở lý thuyết và trích dẫn (TL.04).
2. **Hàm chọn goal** `core/approach.py`:
   - ứng viên trên vòng tròn bán kính r = 1.0 m quanh người, mỗi 15°;
   - chi phí `J = w1·C_obstacle + w2·C_social + w3·C_path + w4·C_orientation`;
   - `C_obstacle`: khoảng cách tới vật cản trên `/map`, loại nếu < 0.35 m;
   - `C_social`: ưu tiên phía trước người (theo hướng người hoặc hướng bàn), tránh phía sau; tránh người khác;
   - `C_path`: độ dài đường A* từ robot (đã có `GridMap.astar`);
   - `C_orientation`: robot quay mặt về người;
   - không có ứng viên hợp lệ thì tăng r lên 1.2, rồi 1.5 m.
3. **Người gọi:**
   - bản bắt buộc: `user_xy` cố định;
   - bản nâng cao: `caller_position` từ tracker (đã có trong `HriCommand`).
4. **Tích hợp FSM:** `come_here` → APPROACHING → tới goal → quay mặt về người → WAITING_TASK, phát tín hiệu.
5. **Unit test:**
   - có vật cản phía trước người thì chọn bên cạnh;
   - goal luôn cách người ≥ 0.9 m;
   - robot hướng về người.
6. **Thử nghiệm sim** (kịch bản `caller_only`, thêm 1 kịch bản có vật cản cạnh người), 10 lượt mỗi cấu hình:
   - Approaching đề xuất;
   - baseline: goal = vị trí người lùi 1 m theo đường thẳng.

   Đo: khoảng cách dừng, góc lệch so với hướng mặt người, thời gian, thành công.

### 3.4 Tìm kiện theo khu vực (GĐ2) – **P0, ~2 ngày**

- **Khai báo khu tìm kiếm** (yaml): tên khu (khớp `zones` của web), danh sách điểm quan sát (x, y, yaw).
  - Sim: Storage Room (7..10.5), 2–3 điểm.
- **Tại mỗi điểm:** dừng → quay chậm 360° (action `Spin`) hoặc 3 hướng → chờ `/hri/package` có `label == target`.
- **Thấy kiện:** ghi toạ độ, sang SELECTING_SAFE_GOAL (hoặc thẳng REPORTING nếu chưa làm 3.5).
- **Hết khu mà chưa thấy:** REPORTING "không tìm thấy".
- **Test sim:** `find_package jetson` → thấy kiện ở (9.2, 0); sai số < 0.15 m (ArUco đã đạt 0.05–0.09 m).

### 3.5 Chọn vị trí an toàn gần kiện (TL.08, GĐ5) – **P1, ~1 ngày**

- Dùng lại hàm chấm điểm của 3.3, với tâm là kiện hàng.
- Thêm chi phí cho người đứng gần kiện: không vào trong 1.2 m của người, và vẫn phải nhìn thấy marker (≤ 2.5 m, góc nhìn ≤ 45°).
- **Test sim:** kịch bản `near_package` (người đứng (8.6, 0.6)) → robot dừng ở vị trí quan sát, không xâm phạm không gian người.

### 3.6 Social Costmap (NAV.04) – **P0 nếu giữ 3 phương pháp, ~2–3 ngày**

**Cách nhanh, khuyến nghị:**
1. Node `social_costmap` (Python) phát `/social_costmap` (`OccupancyGrid`, frame map, 0.05 m, cập nhật 5 Hz) từ `/hri/humans`.
2. Mỗi người là một Gaussian bất đối xứng:
   - σ phía trước tăng theo vận tốc (vd σ_front = 0.5 + 0.8·|v|), σ hai bên 0.4, σ phía sau 0.3;
   - giá trị 0–100, cắt bớt ở mức "cao nhưng không lethal" để Nav2 vẫn đi qua được khi bắt buộc.
3. Thêm vào **global và local costmap** của Nav2 một layer `nav2_costmap_2d::StaticLayer` thứ hai:
   - `map_topic: /social_costmap`, `subscribe_to_updates: true`, `trinary_costmap: false`, `use_maximum: true`;
   - file `config/nav2_social.yaml` truyền qua `NAV_PARAMS` của `02_nav.sh`.

**Cách chuẩn hơn (nếu còn thời gian):** plugin C++ `costmap_2d::Layer` trong `hri_sim_tools`, đọc `/hri/humans` trực tiếp.

**Việc tiếp:**
- Thêm "phương pháp" cho `run_experiment.sh` / `04_yield_test.sh`: `baseline` | `social` (Nav2 + Social Costmap, không phản ứng quyết định) | `proposed` (Social Costmap + FSM).
- **Kiểm tra:** RViz thấy vùng chi phí quanh người; Nav2 đi vòng xa hơn ở hành lang rộng; ở hành lang hẹp robot vẫn kẹt hoặc đi sát (đây chính là luận điểm cho phương pháp đề xuất).

### 3.7 Collision Monitor (NAV.09) – **P0, ~1 ngày**

- Gói `nav2_collision_monitor` (đã cài sẵn trong Humble).
- **Chuỗi lệnh vận tốc:** controller → `cmd_vel_nav` → collision_monitor → `cmd_vel`. Cần remap trong launch Nav2 của dự án.
- **Vùng:**
  - polygon STOP trước robot ~0.25 m;
  - SLOWDOWN ~0.5 m (giảm 50 %);
  - nguồn `/scan`.
- **Test sim:**
  - người bước sát robot thì robot dừng **dù tầng xã hội có lỗi**;
  - các kịch bản cũ không bị dừng thừa.
- **Báo cáo:** nêu đây là lớp an toàn độc lập với logic xã hội, như kế hoạch yêu cầu.

### 3.8 Tín hiệu robot (GĐ2, GĐ3) – **P1, ~0.5 ngày**

- Create 3 có `/cmd_audio` (`irobot_create_msgs/AudioNoteVector`) và `/cmd_lightring` (`LightringLeds`).
- **3 tín hiệu:**
  - "đã nhận lệnh" (2 nốt + đèn xanh);
  - "đang nhường đường" (đèn vàng);
  - "xin nhường đường" khi BLOCKED (chuỗi nốt + đèn đỏ nhấp nháy).
- Kiểm tra trên sim (nếu plugin hỗ trợ) và trên robot thật.

### 3.9 Báo cáo trên Web (GĐ6) – **P0, ~0.5 ngày**

- FSM phát `/hri/task_status` theo từng trạng thái. Khi thấy kiện: `"Package found in Storage Room"`, lấy tên khu từ `zones`.
- **Kiểm tra web:** bản đồ, robot, người, kiện, đường chỉ dẫn từ `user_xy` tới kiện, trạng thái nhiệm vụ.
- Nút web: come_here, find_package, stop, resume, cancel, go_home.

### 3.10 Việc phụ trên sim

| ID | Việc | Ưu tiên | Công |
|---|---|---|---|
| 3.10a | Tinh chỉnh tham số Nav2 (NAV.10): tốc độ, inflation, tolerance cho hành lang 1.0 m | P1 | 0.5 |
| 3.10b | Người mô phỏng biết né robot (social force), giống người thật hơn (`Huong_dan.md` F.10) | P2 | 1.5 |
| 3.10c | Chạy thử CoHAN-Nav2 (NAV.03) | P2 / bỏ | 2+ |

---

## 4. Thí nghiệm trên sim (TL.10) – **P0, ~3 ngày (chủ yếu máy chạy)**

### 4.1 Social Yielding – 3 phương pháp

| Kịch bản | Mục đích | Số lượt mỗi phương pháp |
|---|---|---|
| `narrow_corridor` | Nhường đường (TH2) | ≥ 5 (GT) + 3 (AMCL) |
| `wide_headon` | Vòng tránh (TH1) | ≥ 5 (GT) + 3 (AMCL) |
| `crossing` | Người cắt ngang | ≥ 5 |
| `blocker` | Người đứng chắn rồi đi | ≥ 5 |
| `long_blocker` | BLOCKED | ≥ 3 |
| `direction_change` | Người đổi hướng đột ngột (nâng cao) | ≥ 3 |

- **Phương pháp:** `baseline` / `social` / `proposed`.
- Tổng ~100 lượt × ~4 phút ≈ 7 giờ máy. Chạy qua đêm: `RUNS=5 ./scripts/run_experiment.sh ...`.
- **Chỉ số** (theo kế hoạch):
  - khoảng cách nhỏ nhất tới người;
  - tỉ lệ hoàn thành;
  - thời gian;
  - số lần dừng không cần thiết;
  - thời gian khôi phục;
  - thêm: số lần lệch làn, số lần tránh sang bên.
- **Trước khi chạy:** tách `results/summary.csv` theo phiên bản code. Hiện file còn lẫn dòng của các phiên bản cũ. Thêm cột `method` và `scenario`.

### 4.2 Social Approaching

10 lượt × 2 phương pháp × 2 kịch bản (mục 3.3.6).

### 4.3 Demo đầy đủ trên sim

- Kịch bản `full_demo` (người cắt ngang ở workspace, người trong hành lang hẹp, người cạnh kiện) với FSM chạy từ `come_here` đến REPORTING.
- 3 lượt, quay màn hình (Gazebo + RViz + Web).

### 4.4 Phân tích

- **Script `scripts/analyze_results.py`:**
  - bảng trung bình ± độ lệch chuẩn theo kịch bản × phương pháp;
  - kiểm định Mann-Whitney U (proposed so với từng phương pháp kia);
  - biểu đồ cột cho các chỉ số;
  - vẽ quỹ đạo robot / người từ các CSV từng lượt.
- **Bảng perception** từ `tracker_eval` (recall, RMSE, sai số vận tốc, ID switch).

---

## 5. Robot thật

Thứ tự theo phụ thuộc. Chi tiết lệnh: `Huong_dan.md` mục C và `Thu_nghiem_robot_that.md`.

| ID | Việc | Tiêu chí xong | Ưu tiên | Công |
|---|---|---|---|---|
| 5.1 | Kết nối, đồng bộ giờ (chrony), kiểm tra pin / `/scan` (C.0) | `check_robot.sh` OK | P0 | 0.25 |
| 5.2 | Dựng bố cục lab: khu làm việc (bàn người dùng), hành lang hẹp ~1.0 m, hành lang rộng ≥ 2.0 m, "Storage" có kiện | Ảnh bố cục, kích thước đo | P0 | 0.5 |
| 5.3 | Quét bản đồ SLAM sau khi dựng; lưu `maps/real_lab.*`; khai báo `zones`, `user_xy`, các điểm quan sát tìm kiện | Bản đồ liền mạch | P0 | 0.5 |
| 5.4 | Nav2 trên robot thật (NAV.02): đi A→B không có người, 3 lượt; tinh chỉnh nếu cần | 3/3 tới đích | P0 | 0.5 |
| 5.5 | Perception chỉ LiDAR: kiểm tra không có người giả, đối chiếu vị trí (C.3) | Lệch ≤ 0.3 m, không có track giả lâu | P0 | 0.5 |
| 5.6 | Bật NN OAK-D (C.1), đo PER.05 (C.2), vận tốc (C.4) | Bảng sai số theo khoảng cách | P1 | 1 |
| 5.7 | Social Costmap + Collision Monitor trên robot | Thấy vùng chi phí trong RViz; dừng an toàn hoạt động | P0 | 0.5 |
| 5.8 | **Thử nghiệm nhường đường / vòng tránh** (`Thu_nghiem_robot_that.md`): TH2 hẹp + TH1 rộng × 3 phương pháp × ≥ 5 lượt; 2–3 người tham gia; phiếu khảo sát | `results/real/summary.csv`, bag, video | P0 | 2 |
| 5.9 | Thử thêm: người cắt ngang, người đứng chắn (BLOCKED) – mỗi loại 3–5 lượt | CSV + video | P1 | 0.5 |
| 5.10 | Social Approaching trên robot: 10 lượt `come_here` (nút web) | Khoảng cách dừng, góc, thành công | P0 | 0.5 |
| 5.11 | In ArUco, đo cạnh, đặt `marker_size` / `box_depth` (C.7); thử phát hiện 1–4 m | Bảng tỉ lệ phát hiện | P0 | 0.5 |
| 5.12 | Giọng nói bằng micro laptop (C.5): 5 lệnh × 10 lần × 2 người | Tỉ lệ đúng, độ trễ | P1 | 0.5 |
| 5.13 | Cử chỉ bằng webcam (C.6): mỗi cử chỉ 20 lần, 1 m và 2 m | Ma trận nhầm lẫn | P1 | 0.5 |
| 5.14 | **Demo đầy đủ trên robot:** gọi → tiếp cận → "tìm jetson" → gặp người → đi tiếp → thấy kiện → web báo | 3 lượt thành công, video | P0 | 1 |

---

## 6. Báo cáo và nộp bài – **P0, ~4 ngày**

| ID | Việc | Ghi chú |
|---|---|---|
| 6.1 | **Báo cáo** | Mở đầu (lý do đổi đề tài, so với nhóm 11 / 13) → Related Work (WAF proxemics, CoHAN, social costmap) → Kiến trúc → Phương pháp (Approaching: hàm chi phí; Yielding: P4.1–4.3, hysteresis, chờ người đi qua, đứng tránh sang bên, lệch làn, bóng ma; Resuming; Collision Monitor) → Thực nghiệm (sim + thật, 3 phương pháp) → Kết quả → Thảo luận và hạn chế → Kết luận |
| 6.2 | **Hình và bảng** | Kiến trúc, FSM, ví dụ hàm chi phí Approaching, quỹ đạo, bảng kết quả, biểu đồ, ảnh bố cục lab |
| 6.3 | **Hạn chế trung thực** | Người sim không phản ứng với robot; số lượt nhỏ; định vị AMCL; chỉ dùng LiDAR (nếu không kịp OAK-D) |
| 6.4 | **Video demo** (3–5 phút) | Sim + robot thật, có chú thích trạng thái FSM |
| 6.5 | **Slide** bảo vệ | |
| 6.6 | **Dọn code** | README chạy lại từ đầu, xoá file tạm, test pass, commit cuối, tag phiên bản nộp |

---

## 7. Đường găng (thứ tự phụ thuộc)

```
2.1 git ─► 3.1 FSM ─► 3.2 Resuming ─► 3.4 Tìm kiện ─► 3.9 Web báo cáo ─► 4.3 Demo sim
                 └─► 3.3 Approaching ──────────────────────────────┘
3.6 Social Costmap ─► 3.7 Collision Monitor ─► 4.1 Thí nghiệm sim 3 phương pháp ─► 4.4 Phân tích
                                                             │
5.1–5.5 Robot thật cơ bản ─► 5.7 ─► 5.8 Thử nghiệm thật ─► 5.14 Demo thật ─► 6 Báo cáo / video
```

- **Có thể làm song song:** các bước robot thật cơ bản (5.1–5.5, 5.11) vào những ngày có robot, trong khi sim chạy thí nghiệm.
- **Tổng ước lượng:** P0 ≈ 28–32 ngày công; thêm P1 ≈ 5 ngày.

---

## 8. Lịch gợi ý (6 tuần; nén lại nếu hạn gần hơn)

| Tuần | Việc |
|---|---|
| 1 | 2.1–2.3 · 3.1 FSM · 5.1–5.4 khi có robot (bản đồ, Nav2) |
| 2 | 3.2 Resuming · 3.3 Approaching · 3.4 Tìm kiện · 3.9 Web |
| 3 | 3.6 Social Costmap · 3.7 Collision Monitor · 3.5 (P1) · bắt đầu 4.1 chạy qua đêm |
| 4 | 4.1–4.4 thí nghiệm sim + phân tích · 5.5, 5.7, 5.11 trên robot |
| 5 | 5.8–5.10 thử nghiệm robot thật · 5.12–5.13 (P1) · 5.14 demo thật |
| 6 | 6.1–6.6 báo cáo, video, slide, dọn code |

**Nếu chỉ còn ~3 tuần:**
- Bỏ 3.5, 3.8, 3.10, 5.6, 5.9, 5.12, 5.13.
- Social Costmap chỉ làm bản StaticLayer.
- Thí nghiệm sim chỉ narrow + wide_headon + blocker.
- Thử nghiệm thật chỉ TH1 + TH2 + demo.

---

## 9. Checklist theo dõi

- [ ] 1 Chốt phạm vi (1.1–1.6)
- [ ] 2.1 Git + GitHub · [ ] 2.2 Interface · [ ] 2.3 Hình kiến trúc / FSM
- [x] 3.1 FSM (sim) · [ ] 3.2 Resuming · [ ] 3.3 Approaching · [ ] 3.4 Tìm kiện · [ ] 3.5 Safe goal (P1)
- [ ] 3.6 Social Costmap · [ ] 3.7 Collision Monitor · [ ] 3.8 Tín hiệu (P1) · [ ] 3.9 Web báo cáo
- [ ] 4.1 Thí nghiệm yielding 3 phương pháp · [ ] 4.2 Approaching · [ ] 4.3 Demo sim · [ ] 4.4 Phân tích
- [ ] 5.1–5.4 Robot, bản đồ, Nav2 · [ ] 5.5 Perception LiDAR · [ ] 5.6 OAK-D (P1) · [ ] 5.7 Costmap + an toàn
- [ ] 5.8 Thử nghiệm TH1 / TH2 · [ ] 5.9 Cắt ngang / chắn (P1) · [ ] 5.10 Approaching thật · [ ] 5.11 ArUco
- [ ] 5.12 Giọng nói (P1) · [ ] 5.13 Cử chỉ (P1) · [ ] 5.14 Demo thật
- [ ] 6.1 Báo cáo · [ ] 6.2 Hình · [ ] 6.4 Video · [ ] 6.5 Slide · [ ] 6.6 Dọn code
