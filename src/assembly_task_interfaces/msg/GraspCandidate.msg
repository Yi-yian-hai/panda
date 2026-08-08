std_msgs/Header header

string candidate_id
string object_id
string grasp_type

geometry_msgs/Pose pregrasp_pose
geometry_msgs/Pose grasp_pose
geometry_msgs/Pose retreat_pose

geometry_msgs/Vector3 approach_vector
geometry_msgs/Vector3 closing_axis

geometry_msgs/Point[2] contact_points

float32 required_opening_m
float32 score

bool geometric_feasible
bool ik_checked
bool collision_checked

string feasibility_reason
string[] constraints
