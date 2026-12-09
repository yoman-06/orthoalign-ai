# Fused 6-DOF error from the two cameras (top + side). Translations in px, rotations in rad.
std_msgs/Header header
float32 surge_px
float32 sway_px
float32 heave_px
float32 roll_rad
float32 pitch_rad
float32 yaw_rad
bool top_valid
bool side_valid
bool valid            # false => no motion allowed
string reason         # why invalid (empty if valid)
