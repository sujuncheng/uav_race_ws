#!/usr/bin/env bash
# The server owns the ROS API. The viewer only needs Gazebo transport.
set -eo pipefail
[[ "${V9_ISOLATED:-}" == race ]] || exit 2
source /usr/share/gazebo/setup.sh
export GAZEBO_MODEL_DATABASE_URI=""
# Gazebo Classic can crash while the Qt window initializes. Retry that
# startup failure once, without restarting physics or the flight process.
SECONDS=0
gzclient && exit 0
status=$?
if (( status == 139 && SECONDS < 10 )); then
    echo "Gazebo 窗口初始化异常，重试一次" >&2
    exec gzclient
fi
exit "$status"
