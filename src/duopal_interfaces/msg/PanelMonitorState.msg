std_msgs/Header header
# Internal force along the panel long axis [N]: positive stretches, negative squeezes.
float64 f_int
# max(|roll|, |pitch|) of the panel [rad].
float64 tilt
float64 peak_f_int
float64 peak_tilt
float64 margin_f_int
float64 margin_tilt
bool armed
bool broken
string reason
