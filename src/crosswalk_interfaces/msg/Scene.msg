# Road users seen by the lidar, in the world frame.
std_msgs/Header header
Car[] cars
Pedestrian[] pedestrians
# How far from the robot (along the lane, against the traffic) each lane is visible. [m]
# Beyond that there may be a car the lidar cannot see (e.g. hidden by pedestrians).
float32[2] visible_range
