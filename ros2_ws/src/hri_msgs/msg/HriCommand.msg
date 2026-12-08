# Lệnh của người dùng sau khi đã hiểu ý định (voice / gesture / nút Web App). Topic: /hri/command
string COME_HERE=come_here
string FIND_PACKAGE=find_package
string STOP=stop
string RESUME=resume
string GO_HOME=go_home
string CONFIRM=confirm
string CANCEL=cancel

std_msgs/Header header
string intent             # một trong các hằng ở trên
string target             # tham số, ví dụ "jetson" cho FIND_PACKAGE
string modality           # "voice" | "gesture" | "button" | "text"
float32 confidence        # 0..1
string raw_text           # câu nói gốc / tên cử chỉ
geometry_msgs/Point caller_position   # vị trí người ra lệnh trong map nếu biết
bool caller_position_valid
