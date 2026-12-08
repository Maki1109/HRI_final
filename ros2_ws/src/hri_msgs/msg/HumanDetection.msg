# Một phép đo người (chưa có ID), đã chuyển sang frame của header mảng (thường là "map").
geometry_msgs/Point position      # x, y (m); z bỏ qua
float32 confidence                # 0..1 (độ tin cậy của bộ phát hiện)
float32 yaw                       # hướng mặt/thân người (rad), nếu bộ phát hiện đo được
bool yaw_valid                    # false nếu không đo được hướng
