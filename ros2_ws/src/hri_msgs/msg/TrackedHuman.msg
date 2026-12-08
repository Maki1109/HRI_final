# Một người đang được theo dõi (đầu ra của Perception, PER.04-07).
# Frame = header của TrackedHumanArray (luôn là "map").
uint32 id                         # ID ổn định trong suốt thời gian theo dõi (>= 1)
builtin_interfaces/Time stamp     # lần cuối có phép đo khớp với người này
geometry_msgs/Point position      # x, y (m)
geometry_msgs/Vector3 velocity    # vx, vy (m/s)
float32 orientation               # yaw (rad): hướng đi hoặc hướng mặt
bool orientation_valid            # false khi người đứng yên lâu và không có nguồn đo hướng mặt
float32 confidence                # 0..1
float32[4] position_covariance    # [xx, xy, yx, yy] (m^2)
string source                     # nguồn đo gần nhất: "lidar" | "oakd" | "mock"
