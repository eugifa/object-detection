uint32 station_id
geometry_msgs/Pose pose
# Population covariance of the current window in world x/y (m², row-major).
float64[4] position_covariance
# Index in the current detection batch; -1 while the track is held.
int64 detection_index -1
