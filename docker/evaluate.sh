#!/usr/bin/env bash
# Seria przejazdów bez okien: symulacja + rozwiązanie + ewaluator w osobnym kontenerze.
#
#   ./docker/evaluate.sh <etykieta> <scenariusz> <liczba> [tryb] [seed] [params symulacji]
#   ./docker/evaluate.sh hard hard 40
#   ./docker/evaluate.sh naive_hard hard 40 naive
#
# Wyniki trafiają do wyniki/ (albo $OUT). Kilka serii może działać równolegle.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
label=$1; scenario=$2; attempts=$3; mode=${4:-full}; seed=${5:-42}; params=${6:-}
OUT="${OUT:-$REPO/wyniki}"; mkdir -p "$OUT"
source "$REPO/docker/gpu_flags.sh"
# Osobna sieć kontenera: równoległe symulacje nie widzą swoich topiców.
docker run --rm -i --name "lab10_$label" --shm-size=1g "${gpu[@]}" \
    -v "$REPO:/repo:ro" -v "$REPO/.build:/build:ro" -v "$OUT:/out" arm/lab10-solution \
    bash -s -- "$label" "$scenario" "$attempts" "$mode" "$seed" "$params" <<'IN'
source /repo/docker/in_container.sh
sim=(gui:=false rviz:=false scenario:="$2" seed:="$5"); [ -n "$6" ] && sim+=(params:="$6")
ros2 launch crosswalk_sim sim.launch.py "${sim[@]}" \
    >/out/$1_symulacja.log 2>&1 </dev/null &
ros2 launch crosswalk_solution solution.launch.py mode:="$4" >/out/$1_rozwiazanie.log 2>&1 </dev/null &
ros2 run crosswalk_evaluation evaluator --ros-args -p attempts:="$3" -p label:="$1" -p out:=/out \
    </dev/null 2>&1 | tee /out/$1_ocena.log
chown -R --reference=/out /out
IN
