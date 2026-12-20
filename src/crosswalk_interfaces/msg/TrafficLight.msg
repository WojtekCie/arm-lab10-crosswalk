# Pedestrian signal state recognized in the camera image.
uint8 UNKNOWN=0     # signal hidden or out of view
uint8 RED=1
uint8 GREEN=2       # steady green
uint8 BLINKING=3    # blinking green: entering is no longer allowed

std_msgs/Header header
uint8 state
# How many seconds ago green came on: interval [age_min, age_max].
# The start lies between the last frame with red and the first one with green.
# -1 = the start was not seen and the age is unknown.
float32 age_min
float32 age_max
