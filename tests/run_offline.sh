#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m unittest discover -s tests -v
python3 -m race_mission.simulation --stress 100
