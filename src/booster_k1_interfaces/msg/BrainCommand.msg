# Behavioral intent sent from Brain -> Perceptor (relative topic "commands", default /robot/commands)

string BACKEND_RL_ONNX="rl_onnx"
string BACKEND_PINOCCHIO_PD="pinocchio_pd"

std_msgs/Header header

string active_behavior "stand"
string controller_backend "rl_onnx"
bool emergency_stop false
bool enable_obstacle_slowdown true

# Desired body velocity before middle-layer profiling/safety [m/s, m/s, rad/s]
float64 cmd_vx 0.0
float64 cmd_vy 0.0
float64 cmd_wz 0.0

# Desired head angles [rad]
float64 head_yaw 0.0
float64 head_pitch 0.0

# Desired CoM height offset [m]
float64 com_height_offset 0.0

# Optional arm joint targets [rad] (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw)
bool use_arm_joint_targets false
float64[4] left_arm_q
float64[4] right_arm_q

# Optional Cartesian target in trunk frame [m] for right-hand CLIK
bool use_right_hand_ik false
geometry_msgs/Point right_hand_target_body
