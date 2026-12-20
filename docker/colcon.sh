#!/usr/bin/env bash
# Buduje pakiety z src/ w kontenerze i uruchamia testy jednostkowe.
# Wynik trafia do .build/ obok src/, więc kolejne kontenery go współdzielą.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$REPO/.build"
docker run --rm -v "$REPO:/repo" -v "$REPO/.build:/build" arm/lab10-solution bash -c '
set -e
source /opt/ros/jazzy/setup.bash; source /arm_ws/install/setup.bash
cd /build
colcon build --symlink-install --base-paths /repo/src 2>&1 | tail -15
source install/local_setup.bash
cd /repo/src/crosswalk_solution && python3 -B -m pytest -q -p no:cacheprovider test
chown -R '"$(id -u):$(id -g)"' /build /repo/src'
