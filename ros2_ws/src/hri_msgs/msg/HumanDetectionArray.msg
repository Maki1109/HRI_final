# Đầu vào của human_tracker. header.stamp = thời điểm đo (thời điểm của scan/ảnh).
std_msgs/Header header
string source                     # "lidar" | "oakd" | "mock"
HumanDetection[] detections
