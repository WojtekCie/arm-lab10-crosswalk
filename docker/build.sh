#!/usr/bin/env bash
# Buduje obraz arm/lab10-solution. Wymaga obrazu arm/lab10 (skrypt arm_10_build.sh z LabARM).
set -euo pipefail
docker build -t arm/lab10-solution "$(dirname "${BASH_SOURCE[0]}")"
