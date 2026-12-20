#!/usr/bin/env bash
# Records material for the video (no windows): ./docker/record_demo.sh <folder> <scenario> <count> [seed] [mode]
# The simulation runs at 0.5 speed so that no frames are lost. tools/make_video.py builds the video.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$(mkdir -p "$1" && cd "$1" && pwd)"
source "$REPO/docker/gpu_flags.sh"
docker run --rm -i --name "lab10_demo_$(basename "$OUT")" --shm-size=2g "${gpu[@]}" \
    -v "$REPO:/repo:ro" -v "$REPO/.build:/build:ro" -v "$OUT:/out" arm/lab10-solution \
    bash -s -- "$2" "$3" "${4:-7}" "${5:-full}" "${CAMERA:-[-11.5,-9.0,6.5,0,0.42,0.62]}" <<'IN'
source /repo/docker/in_container.sh
ros2 launch crosswalk_sim sim.launch.py gui:=false rviz:=false scenario:="$1" seed:="$3" \
    params:="world.overview_camera=true world.overview_camera_rate=25 world.real_time_factor=0.5 world.overview_camera_pose=$5" \
    >/out/simulation.log 2>&1 </dev/null &
ros2 launch crosswalk_solution solution.launch.py mode:="$4" >/out/solution.log 2>&1 </dev/null &
python3 /repo/tools/record_demo.py /out "$2" </dev/null
chown -R --reference=/out /out
IN
