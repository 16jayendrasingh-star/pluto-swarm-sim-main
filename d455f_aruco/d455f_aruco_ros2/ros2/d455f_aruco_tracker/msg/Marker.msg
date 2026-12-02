int32 id
# DETECTED, TRACKED, PREDICTED or LOST.
string status
bool decoded
# True when position comes from a fresh, accepted floor-relative observation.
bool verified

# Floor-relative metres and metres/second in MarkerArray.header.frame_id.
# Position is raw or Kalman-filtered, according to the publisher's output mode.
# PREDICTED is an estimate without a fresh observation.
# Unavailable numeric values are NaN.
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64 height_m
float64 observation_age_s

# Axial depth in the camera's depth optical frame, in metres.
float64 depth_m
float64 center_depth_m
float64 corner_avg_depth_m
bool depth_confirmed
string depth_detail

bool approximate_pose
string measurement_source
string reason
