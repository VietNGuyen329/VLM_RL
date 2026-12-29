string id
# Stable bbox color for this ByteTrack lifetime; empty when no color is free.
string bbox_color
float32 confidence
float32 bbox_x_min
float32 bbox_y_min
float32 bbox_x_max
float32 bbox_y_max
# Torso depth in metres along the camera axis; NaN when no valid 3-D point exists.
float32 distance_m
bool orientation_valid
float32 body_yaw_rad
social_perception/Keypoint2D[] keypoints_2d
social_perception/Keypoint3D[] keypoints_3d
