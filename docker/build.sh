#!/usr/bin/env bash
# Builds the arm/lab10-solution image. Needs the arm/lab10 image (arm_10_build.sh from LabARM).
set -euo pipefail
docker build -t arm/lab10-solution "$(dirname "${BASH_SOURCE[0]}")"
