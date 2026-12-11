# Result of one IK solve published on /ik/{left,right}_hand_pose/result.
# header echoes the request header so subscribers can match results to requests.
std_msgs/Header header

# reachable=true only when a valid joint command was produced.
# reused_plan=true when the command came from the cached plan without a new IK solve
# (target unchanged and the measured joints still lie on the plan).
# error_code: 0 = ok, 1 = no IK solution, 2 = bad request.
bool reachable
bool reused_plan
int32 error_code
string message

# Exactly one point: the next joint command on the plan, i.e. the point after the
# one nearest to the measured joint state. Joint names use the driver's semantic names.
trajectory_msgs/JointTrajectory trajectory
