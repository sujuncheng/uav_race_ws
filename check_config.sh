#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ ! -r devel/setup.bash ]]; then echo "请先运行 bash build.sh" >&2; exit 2; fi
source devel/setup.bash
if [[ $# == 0 ]]; then set -- src/race_mission/config/vehicle.example.yaml; fi
exec python3 -m race_mission.configuration "$@"
