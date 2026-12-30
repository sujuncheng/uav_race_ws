#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ $# != 1 || ! -f "$1" ]]; then
    echo "用法：bash start_physical.sh config/local/vehicle.yaml" >&2
    exit 2
fi
bash check_config.sh "$1"
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
vehicle="$(realpath "$1")"
if [[ "$(rosparam get /uav_ctrl_node/if_physical)" != true ]]; then
    echo "未找到实机 uav_ctrl 控制器。请先启动底座并核对 Master。" >&2
    exit 2
fi
mkdir -p logs
log="$(mktemp -d "$PWD/logs/physical_$(date +%Y%m%d_%H%M%S)_XXXX")"
echo "日志 $log"
exec roslaunch --wait race_mission mission.launch "vehicle:=$vehicle" "log_dir:=$log"
