#!/usr/bin/env bash
# Builds the packages from src/ in a container and runs the unit tests.
# The output goes to .build/ next to src/, so later containers share it.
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
