std_msgs/Header header
float32 bearing          # rad in the vehicle frame, 0 = forward, counter-clockwise positive
float32 range            # first strong echo [m], -1 if none
float32 range_max        # configured range [m]
uint8[] intensities
