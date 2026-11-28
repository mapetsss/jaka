string body_a
string body_b
string geom_a
string geom_b
# 使用世界坐标系；法向从 geom_a 指向 geom_b。
geometry_msgs/Point position
geometry_msgs/Vector3 normal
# 穿透深度单位为 m，仅发生穿透时为正；法向力单位为 N，表示压缩力的大小。
float64 penetration
float64 normal_force
bool massage_pair
