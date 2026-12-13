std_msgs/Header header
bool yield_right
bool head_on
bool corridor_occupied
float64 speed_scale
bool slot_conflict
bool estop
geometry_msgs/Point conflict_point
string reason
# Request to back away from the other robot, and that robot's last position (map frame).
bool back_off
geometry_msgs/Point other
