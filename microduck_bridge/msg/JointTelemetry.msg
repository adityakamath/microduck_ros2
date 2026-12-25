# Per-joint servo data in the same name order as joint_states.
std_msgs/Header header
string[] name
float64[] target_position_rad
float64[] current_magnitude_amp
# -1 means unavailable. 0 armed, 1 braking, 2 holding after impact.
int8[] impact_guard
