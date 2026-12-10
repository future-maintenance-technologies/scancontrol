# Sensor-side timing for one profile, decoded from the 16 bytes the scanCONTROL
# appends to every profile. Published alongside each point cloud.

# Same stamp and frame_id as the point cloud published for this profile:
# mid-exposure, mapped from the sensor clock onto the host clock.
std_msgs/Header header

# Host clock when the profile reached the driver.
builtin_interfaces/Time received

# Sensor profile counter (24 bit); a step greater than 1 means profiles were lost.
uint32 profile_number

# Sensor clock, seconds, when the shutter opened and closed for this profile.
# Free running from power-on, wraps every 128 s, not synchronised to ROS time.
float64 shutter_opened
float64 shutter_closed

# Encoder value x2 or digital input state, depending on sensor configuration.
uint16 enc_times2_or_digin
