# Common settings inside the container (to be sourced).
source /opt/ros/jazzy/setup.bash
source /arm_ws/install/setup.bash
[ -f /build/install/local_setup.bash ] && source /build/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1
