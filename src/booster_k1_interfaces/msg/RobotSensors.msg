# Aggregated low-level sensor state sent from RobotBody -> Perceptor (relative topic "sensors", default /robot/sensors)

uint8 NUM_JOINTS=22

string BACKEND_RL_ONNX="rl_onnx"
string BACKEND_PINOCCHIO_PD="pinocchio_pd"

std_msgs/Header header

# Canonical 22-DoF joint order (2 head + 4 left arm + 4 right arm + 6 left leg + 6 right leg)
float64[22] joint_pos
float64[22] joint_vel
float64[22] joint_effort

# Trunk IMU state
geometry_msgs/Quaternion orientation
geometry_msgs/Vector3 angular_velocity
geometry_msgs/Vector3 linear_acceleration

# Base pose/twist estimate (from sim odometry or kinematics)
geometry_msgs/Pose base_pose
geometry_msgs/Twist base_twist

# Active low-level controller status & measured loop frequency [Hz]
string active_backend "rl_onnx"
bool is_fallen false
float64 loop_rate_hz 0.0
