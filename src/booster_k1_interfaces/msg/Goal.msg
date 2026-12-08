# Goal sent from UserInterface -> Brain (relative topic "goal", default /robot/goal)

string MODE_STAND="stand"
string MODE_WALK_VEL="walk_vel"
string MODE_GOTO_POSE="goto_pose"
string MODE_TRACK_TARGET="track_target"
string MODE_WAVE="wave"
string MODE_KINEMATIC_POSE="kinematic_pose"
string MODE_ESTOP="estop"

string BACKEND_RL_ONNX="rl_onnx"
string BACKEND_PINOCCHIO_PD="pinocchio_pd"

std_msgs/Header header

string mode "stand"
string controller_backend "rl_onnx"

# Desired planar velocity in body frame [m/s, m/s, rad/s]
float64 vx 0.0
float64 vy 0.0
float64 wz 0.0

# Desired 2D navigation pose in world/odom frame [m, m, rad]
float64 target_x 0.0
float64 target_y 0.0
float64 target_yaw 0.0

# Desired head angles [rad] (yaw, pitch)
float64 head_yaw 0.0
float64 head_pitch 0.0

# Optional CoM height offset [m] for kinematic_pose / crouch
float64 com_height_offset 0.0

# Optional arm joint targets [rad] (shoulder_pitch, shoulder_roll, elbow_pitch, elbow_yaw)
bool use_arm_joint_targets false
float64[4] left_arm_q
float64[4] right_arm_q

# Optional Cartesian target in trunk frame [m] for whole-body / arm CLIK
bool use_right_hand_ik false
geometry_msgs/Point right_hand_target_body
