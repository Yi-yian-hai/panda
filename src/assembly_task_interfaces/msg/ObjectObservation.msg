std_msgs/Header header

string observation_id
string object_id
string class_name
string source_sensor

float32 confidence

bool detected
bool orientation_valid
bool measurement_valid

geometry_msgs/Pose pose
geometry_msgs/Vector3 size

geometry_msgs/Vector3 long_axis
geometry_msgs/Vector3 short_axis
geometry_msgs/Vector3 surface_normal

float32 distance_m
float32 measurement_quality

string[] status_reasons
