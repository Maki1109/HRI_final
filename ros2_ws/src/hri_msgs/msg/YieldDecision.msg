# Đầu ra của Social Yielding (P4) cho Context-Aware Behavior Manager (FSM). Topic: /hri/yield_decision
uint8 CONTINUE=0          # không có xung đột -> tiếp tục điều hướng
uint8 AVOID=1             # có xung đột nhưng đủ chỗ đi vòng -> để Nav2 + social costmap né
uint8 SLOW_DOWN=2         # xung đột, chưa chắc đi vòng được / người đổi hướng -> giảm tốc (speed_limit)
uint8 YIELD=3             # không đủ chỗ hoặc quá gần -> dừng, nhường đường, chờ
uint8 CLEAR_TO_RESUME=4   # đang nhường mà lối đi đã thông đủ lâu -> khôi phục nhiệm vụ
uint8 BLOCKED=5           # bị chặn quá lâu (> blocked_timeout) -> báo cáo / xin trợ giúp

std_msgs/Header header
uint8 decision
string decision_name
uint32 human_id           # người gây ra quyết định (0 nếu không có)
float32 ttca              # Time to Closest Approach (s); -1 nếu không có xung đột
float32 min_distance      # khoảng cách nhỏ nhất dự đoán trong horizon (m); -1 nếu không có
float32 current_distance  # khoảng cách hiện tại robot-người (m); -1 nếu không có
float32 free_width        # khe trống lớn nhất bên cạnh người tại điểm xung đột (m); -1 nếu không tính
float32 speed_limit       # m/s đề xuất khi SLOW_DOWN/YIELD; -1 = không giới hạn
float32 state_duration    # đã ở quyết định hiện tại bao lâu (s)
string reason             # giải thích ngắn (log / Web App)
