# Processed perception & state sent from Perceptor -> Brain (relative topic "percepts", default /robot/percepts)

std_msgs/Header header

# Estimated planar robot pose in odom/world frame [m, m, rad]
float64 pose_x 0.0
float64 pose_y 0.0
float64 pose_yaw 0.0

# Estimated trunk orientation [rad] and CoM height [m]
float64 roll 0.0
float64 pitch 0.0
float64 yaw 0.0
float64 com_height 0.0
bool is_fallen false

# Visual target extracted from RGB-D camera in trunk/body frame [m]
bool target_detected false
geometry_msgs/Point target_pos_body
float64 target_bearing_yaw 0.0
float64 target_distance 0.0

# Minimum obstacle distances in 3 horizontal depth sectors [m]
float64 obstacle_dist_left 10.0
float64 obstacle_dist_center 10.0
float64 obstacle_dist_right 10.0

# Actual head yaw angle [rad] and corridor free depth along current head gaze [m]
float64 head_yaw 0.0
float64 gaze_distance 10.0

# True when the corridor straight ahead is a visible sealed dead-end cul-de-sac
bool front_dead_end false
