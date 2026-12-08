# Behavior Manager (FSM) – TL.06 / TL.07

Code:
- `ros2_ws/src/hri_perception/hri_perception/core/fsm.py` – lõi, không phụ thuộc ROS.
- `hri_perception/behavior_manager.py` – node ROS, gọi Nav2 / Create 3.
- Unit test: `test/test_fsm.py` (20 test).

FSM điều phối nhiệm vụ theo lệnh người dùng và theo quyết định xã hội từ `yield_decision`. Nó nhớ phần nhiệm vụ còn dang dở và tự làm tiếp sau khi tránh hoặc nhường đường.

## 1. Kiến trúc

```
 voice / gesture / web ──► /hri/command ─────────────┐
 yield_decision ──► /hri/yield_decision ─────────────┤
                    /hri/yield_wait_pose ────────────┤
                    /hri/avoid_path ─────────────────┤      ┌──────────────────────────┐
 human_tracker ───► /hri/humans ─────────────────────┼─────►│ behavior_manager         │
 aruco_detector ──► /hri/package ────────────────────┤      │  BehaviorFSM (core/fsm)  │
 map_server ──────► /map ; Create 3 ► /dock_status ──┘      │  Nav2Adapter             │
                                                            └───┬──────────┬───────────┘
   /hri/task_status, /hri/fsm_state ◄── (web_dashboard hiển thị)│          │
   /cmd_lightring, /cmd_audio      ◄── (tín hiệu Create 3)      │          │
                     Nav2: navigate_through_poses, backup, spin,│          │ Create 3: /undock
                     clear_entirely_{global,local}_costmap  ◄───┘          └──►
```

## 2. Trạng thái

| Trạng thái | Ý nghĩa | Trạng thái trong kế hoạch |
|---|---|---|
| IDLE | Chờ lệnh, hoặc vừa xong / thất bại (xem phần chi tiết của status) | – |
| UNDOCKING | Rời dock trước khi làm nhiệm vụ | – |
| APPROACHING | Tiếp cận người gọi (`come_here`) | APPROACHING |
| WAITING_TASK | Đã tới cạnh người, chờ giao nhiệm vụ | – |
| NAVIGATING | Đi theo lộ trình (`go_to`) | NAVIGATING |
| SEARCHING | Tìm kiện: tới từng điểm quan sát rồi quay quét 360° | SEARCHING |
| RETURNING | Về vị trí nhà (`go_home`) | – |
| AVOIDING | Lệch làn tránh người, không dừng | AVOIDING |
| YIELDING | Nhường đường: dừng, hoặc đứng tránh sang bên | YIELDING / WAITING |
| BLOCKED | Nhường quá lâu: phát tín hiệu xin nhường, vẫn chờ | (YIELDING) |
| RESUMING | Đường đã thông: huỷ goal chỗ chờ, xoá costmap, gửi lại lộ trình | RESUMING |
| RECOVERING | Nav2 abort: lùi 0.2 m rồi gửi lại | – |
| PAUSED | Người dùng ra lệnh `stop` | – |
| REPORTING | Đã tìm thấy kiện, hoặc tìm hết các điểm mà không thấy | REPORTING |

APPROACHING, NAVIGATING, SEARCHING và RETURNING là các **trạng thái di chuyển cơ sở**. Sau AVOIDING, YIELDING, RESUMING, RECOVERING hoặc PAUSED, FSM quay về đúng trạng thái cơ sở trước đó và tiếp tục **phần lộ trình còn lại** (task memory, TL.07).

## 3. Bảng chuyển trạng thái

| Từ | Sự kiện | Sang | Hành động |
|---|---|---|---|
| IDLE / WAITING_TASK / REPORTING | lệnh `go_to` / `come_here` / `find_package` / `go_home` | UNDOCKING nếu đang ở dock, nếu không thì trạng thái cơ sở | tín hiệu `ack`, gửi goal |
| UNDOCKING | undock xong (quá 30 s thì gửi lại, tối đa 3 lần) | trạng thái cơ sở | gửi goal |
| cơ sở / AVOIDING | `AVOID` + `/hri/avoid_path` (mỗi người 1 lần; cách lần trước ≥ 4 s; bỏ qua người ở gần chỗ một người vừa tránh, phòng khi tracker đổi ID) | AVOIDING | chèn 2 điểm lệch làn vào đầu lộ trình còn lại, **preempt** (không dừng) |
| AVOIDING | `CONTINUE` | cơ sở | – |
| cơ sở / AVOIDING | `YIELD` hoặc `BLOCKED` | YIELDING | tín hiệu `yield`. Nếu `wait_aside:=false` thì cancel ngay |
| YIELDING | `/hri/yield_wait_pose` | YIELDING | gửi goal chỗ chờ **thay thế** goal lộ trình (preempt, không cancel trước) |
| YIELDING | quá 0.25 s mà chưa có chỗ chờ | YIELDING | cancel (đứng yên tại chỗ) |
| YIELDING | `BLOCKED` | BLOCKED | tín hiệu `blocked` |
| YIELDING / BLOCKED | `CLEAR_TO_RESUME`, hoặc lệnh `resume` | RESUMING (nếu đã tránh sang bên), nếu không thì về cơ sở | tín hiệu `resume`. Đã tránh sang bên thì: cancel goal chỗ chờ, xoá 2 costmap, chờ 0.3–3 s rồi gửi lộ trình **qua waypoint vừa đi qua** |
| RESUMING | cancel và clear xong (≥ 0.3 s), hoặc quá 3 s | cơ sở | gửi phần lộ trình còn lại |
| cơ sở | Nav2 `succeeded` nhưng robot còn cách đích > 0.5 m | cơ sở | gửi lại |
| cơ sở / AVOIDING | robot không nhích quá 0.1 m trong 30 s (Nav2 treo) | cơ sở | gửi lại goal (preempt), tính 1 lần abort |
| cơ sở | Nav2 `aborted` | RECOVERING → cơ sở | BackUp 0.2 m rồi gửi lại. Quá 5 lần → IDLE "THẤT BẠI" |
| NAVIGATING / RETURNING | tới đích | IDLE "Hoàn thành" | – |
| APPROACHING | tới đích | WAITING_TASK | tín hiệu `arrived` |
| SEARCHING | tới điểm quan sát | SEARCHING (quét) | Spin 360°. Trong lúc quay, bỏ qua YIELD/AVOID vì robot đứng tại chỗ |
| SEARCHING | quay xong | SEARCHING | sang điểm quan sát kế tiếp; hết điểm → REPORTING "Không tìm thấy" |
| SEARCHING / AVOIDING | `/hri/package` đúng nhãn | REPORTING | cancel; báo "Package found in \<khu\>". Nếu thấy kiện lúc đang nhường đường: ghi nhận, báo khi đường thông |
| đang chạy | lệnh `stop` | PAUSED | cancel |
| PAUSED | lệnh `resume` | cơ sở | gửi phần còn lại |
| bất kỳ | lệnh `cancel` | IDLE | cancel, xoá nhiệm vụ |

Khi **APPROACHING**, FSM bỏ qua các quyết định do chính người gọi gây ra, tức người trong bán kính 1.2 m quanh vị trí người gọi. Robot đang đi tới chỗ người đó nên không cần nhường họ.

## 4. Lệnh

Gửi trên `/hri/command` (`hri_msgs/HriCommand`):

| intent | target | Ghi chú |
|---|---|---|
| `come_here` | – | Vị trí người gọi lấy từ `caller_position` nếu `caller_position_valid`, nếu không thì dùng tham số `user_xy` |
| `find_package` | nhãn, ví dụ `jetson` (để trống = kiện bất kỳ) | Đi lần lượt qua `search_viewpoints` |
| `go_to` | tên lộ trình trong `routes`, hoặc `"x1,y1,x2,y2,..."` | Dùng cho thử nghiệm A→B |
| `go_home` | – | Về `home` |
| `stop` / `resume` / `cancel` / `confirm` | – | |

```bash
ros2 topic pub --once /hri/command hri_msgs/msg/HriCommand "{intent: go_to, target: narrow}"
ros2 topic pub --once /hri/command hri_msgs/msg/HriCommand "{intent: find_package, target: jetson}"
ros2 topic echo /hri/task_status
```

## 5. Tham số chính (`behavior_manager`)

| Tham số | Mặc định | |
|---|---|---|
| `react_to_yield` | true | false = baseline, bỏ qua mọi quyết định xã hội |
| `wait_aside` / `avoid` | true / true | Bật/tắt tránh sang bên khi nhường và lệch làn khi AVOID |
| `wait_pose_timeout` | 0.25 s | |
| `resume_min` / `resume_max` | 0.3 / 3.0 s | |
| `backup_dist` / `max_aborts` | 0.2 m / 5 | |
| `stall_timeout` / `stall_dist` | 30 s / 0.1 m | Phát hiện Nav2 treo |
| `avoid_cooldown` / `avoid_same_radius` | 4 s / 1.0 m | Chống lệch làn liên tục khi tracker đổi ID |
| `undock_timeout` / `undock_tries` | 30 s / 3 | |
| `auto_undock` | true | Đọc `/dock_status`; thí nghiệm sim dùng false vì driver tự undock |
| `approach_distance` | 1.0 m | Goal tiếp cận tạm thời, xem mục 7 |
| `zones` | 3 khu của `hri_lab` | `"Tên:xmin:ymin:xmax:ymax"`, giống `web_dashboard` |
| `search_viewpoints` | 2 điểm trong Storage Room | `"Khu:x:y:yaw"` |
| `routes` | `narrow`, `wide` | `"tên:x1,y1,x2,y2,..."` |
| `home`, `user_xy` | (0,0,0), (1.5, 2.2) | |
| `signals` | true | Vòng đèn và âm thanh của Create 3 |

## 6. Chạy

**Thí nghiệm trên sim, FSM điều khiển** (driver chỉ gửi `go_to` và đo):

```bash
USE_FSM=1 ./scripts/run_experiment.sh narrow_corridor narrow     # nhãn fsm_proposed_narrow
USE_FSM=1 ./scripts/run_experiment.sh wide_headon wide
USE_FSM=1 ./scripts/run_experiment.sh narrow_corridor narrow baseline
```

**Chạy tay** (sim hoặc robot, sau khi đã có Nav2 và perception):

```bash
ros2 run hri_perception behavior_manager                       # sim: thêm --ros-args -p use_sim_time:=true
```

## 7. Kết quả trên sim (2026-12-08)

Các lượt dưới đây do FSM điều khiển; driver chỉ gửi lệnh và đo.

| Kịch bản | Lượt | Thành công | Thời gian | Cách người gần nhất | Dừng | Ghi chú |
|---|---|---|---|---|---|---|
| `narrow_corridor` | 3 | 3/3 | 61.4–63.3 s | 0.95–1.31 m | 1 (tránh sang bên) | Driver: 61.6 s, 1.28 m |
| `wide_headon` (sau khi sửa) | 6 | 5/6 | 45.6–47.8 s | 0.70–0.79 m | 1–2 lần, ~2.3 s mỗi lần | Lượt hỏng do Nav2 planner treo khi máy quá tải. Driver (1 lượt): 43.1 s, 0.72 m, 0 lần dừng |

Lỗi phát hiện khi chạy FSM, đã sửa và có unit test:

1. **Lệch làn vào làn người:** sau một lần lệch làn, `/plan` bị cong, nên phía "xa người" bị tính ngược. Robot dừng gấp, cách người 0.37 m.
   Sửa: điểm lệch làn phải cách quỹ đạo dự đoán của người ≥ 0.68 m, không đạt thì thử phía kia.
2. **Điểm lệch làn ở phía sau robot** (`/plan` cũ chưa cập nhật sau preempt).
   Sửa: bắt buộc 2 điểm nằm phía trước robot, và điểm ra xa hơn điểm vào.
3. **Lệch làn thừa:** tracker đổi ID người đứng yên, hoặc `human_id` = 0 khi xung đột vừa mất.
   Sửa: cooldown 4 s; nhận ra cùng người theo vị trí; chỉ lệch làn khi biết người đó là ai.
4. **Nav2 treo** ("missed deadline"): FSM gửi lại goal sau 30 s. Nếu planner treo hẳn thì gửi lại cũng không giúp được; khi đó phải khởi động lại Nav2.

## 8. Còn thiếu / việc tiếp theo

- **Lần dừng ngắn ở hành lang rộng:** khi đi ngang người gọi đứng ở bàn hoặc người đi bộ, khoảng cách chạm ngưỡng `stop_distance` 0.7 m. Cần chỉnh `stop_distance` / `avoid_separation` (việc 3.10a).

- **Social Approaching (3.3):** hiện dùng `simple_approach_goal`, tức điểm đầu tiên đủ trống trên vòng tròn bán kính 1 m quanh người, ưu tiên phía robot đang đứng. Cần thay bằng hàm chi phí J (hướng mặt người, vùng cá nhân, khoảng trống).
- **Tìm kiện (3.4):** luồng đã có. Cần chỉnh `search_viewpoints` theo bản đồ và kiểm trên sim với ArUco.
- **Web (3.9):** `web_dashboard` đã đọc `/hri/task_status`, cần kiểm hiển thị.
- **Robot thật:** `06_robot_yield_test.sh` vẫn dùng driver. Muốn dùng FSM thì chạy `behavior_manager` và thêm `-p use_fsm:=true` cho driver.
