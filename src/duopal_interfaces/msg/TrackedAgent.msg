uint32 id
geometry_msgs/Pose pose
geometry_msgs/Twist twist
# Row-major covariance of (x, y, vx, vy).
float64[16] covariance
# Time since the track was created and since its last measurement [s].
float64 age
float64 since_hit
# Footprint-to-footprint distance to the observing robot [m].
float64 clearance
# Direction of the other robot from the observing one, relative to its heading [rad].
float64 bearing
