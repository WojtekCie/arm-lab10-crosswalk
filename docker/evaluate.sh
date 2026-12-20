#!/usr/bin/env bash
# A series of runs without windows: simulation + solution + evaluator in a separate container.
#
#   ./docker/evaluate.sh <label> <scenario> <count> [mode] [seed] [simulation params]
#   ./docker/evaluate.sh hard hard 40
#   ./docker/evaluate.sh naive_hard hard 40 naive
#
# Output goes to results/ (or $OUT). Several series can run in parallel.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
label=$1; scenario=$2; attempts=$3; mode=${4:-full}; seed=${5:-42}; params=${6:-}
OUT="${OUT:-$REPO/results}"; mkdir -p "$OUT"
source "$REPO/docker/gpu_flags.sh"
# Separate container network: parallel simulations do not see each other's topics.
docker run --rm -i --name "lab10_$label" --shm-size=1g "${gpu[@]}" \
    -v "$REPO:/repo:ro" -v "$REPO/.build:/build:ro" -v "$OUT:/out" arm/lab10-solution \
    bash -s -- "$label" "$scenario" "$attempts" "$mode" "$seed" "$params" <<'IN'
source /repo/docker/in_container.sh
sim=(gui:=false rviz:=false scenario:="$2" seed:="$5"); [ -n "$6" ] && sim+=(params:="$6")
ros2 launch crosswalk_sim sim.launch.py "${sim[@]}" \
    >/out/$1_simulation.log 2>&1 </dev/null &
ros2 launch crosswalk_solution solution.launch.py mode:="$4" >/out/$1_solution.log 2>&1 </dev/null &
ros2 run crosswalk_evaluation evaluator --ros-args -p attempts:="$3" -p label:="$1" -p out:=/out \
    </dev/null 2>&1 | tee /out/$1_evaluation.log
chown -R --reference=/out /out
IN
