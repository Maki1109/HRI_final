# Kiện hàng phát hiện qua ArUco (PER.10). Topic: /hri/package
std_msgs/Header header    # frame_id = "map" nếu chuyển được, ngược lại là frame camera
int32 marker_id
string label              # tên kiện hàng, ví dụ "jetson"
geometry_msgs/Pose pose   # tâm marker
float32 distance          # khoảng cách camera -> marker (m)
