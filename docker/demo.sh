#!/usr/bin/env bash
# Live demo with windows: Gazebo + RViz + solution. The robot gets its goal and crosses by itself.
#
#   ./docker/demo.sh [scenario] [seed]        e.g. ./docker/demo.sh hard 7
#
# Another run (in a second terminal):
#   docker exec -it lab10_demo bash -c 'source /repo/docker/in_container.sh;
#     ros2 topic pub --once /crosswalk/reset std_msgs/msg/Empty; sleep 2; ros2 run crosswalk_solution cross_client'
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
[ -d "$REPO/.build/install" ] || "$REPO/docker/colcon.sh"
source "$REPO/docker/gpu_flags.sh"
echo "GPU: $gpu_name"
xhost +local:root >/dev/null        # container windows on the host screen
docker run --rm -it --name lab10_demo --shm-size=1g "${gpu[@]}" \
    -e DISPLAY -e QT_X11_NO_MITSHM=1 -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$REPO:/repo:ro" -v "$REPO/.build:/build:ro" arm/lab10-solution bash -c "
source /repo/docker/in_container.sh
ros2 launch crosswalk_sim sim.launch.py rviz:=false scenario:=${1:-default} seed:=${2:-0} >/tmp/sim.log 2>&1 &
rviz2 -d /repo/src/crosswalk_solution/config/demo.rviz >/tmp/rviz.log 2>&1 &
ros2 launch crosswalk_solution solution.launch.py autostart:=true"
