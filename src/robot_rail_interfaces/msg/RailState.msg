# Vertical rail state. position_m and target_m are the height of the top of the
# arm-mount beam above the floor. The adapter to hardware works in stroke (metres
# above the lower limit, as the i2rt driver does) and converts with a fixed offset.
std_msgs/Header header
float64 position_m
float64 velocity_mps
# Active motion target; NaN when idle.
float64 target_m
bool moving
# NAVIGATION or MANIPULATION: who may command the rail.
string owner
