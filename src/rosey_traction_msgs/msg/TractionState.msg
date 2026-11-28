# Traction controller state, published every control cycle on /traction/state.

std_msgs/Header header

WheelTraction[] wheels   # in the order of the joint_names parameter

float64 pitch            # pitch from the IMU [rad], 0 when the IMU is stale
float64 scale            # factor applied to linear.x this cycle, in [k_min, 1]
bool enabled             # false: monitor mode, scale is always 1
bool bypass_turning      # turning command passed through unchanged
bool dig_in              # dig-in: high slip or current held for dig_in_time_s while driving forward
bool dig_in_stop         # latched dig-in stop: linear.x is 0 until the command returns to zero
string status            # "ok", or warnings separated by "; "
