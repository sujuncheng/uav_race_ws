#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
base="${UAV_BASE_WS:-$HOME/uav_base_ws}"
if [[ ! -f "$base/devel/setup.bash" ]]; then
  echo "请先在 uav_base_ws 执行 bash build.sh core 或 full" >&2
  exit 2
fi
source "$base/devel/setup.bash"
rospack find uav_ctrl >/dev/null
python3 - <<'PY'
import cv2, numpy, yaml, rospy, tf, mavros_msgs
print("OpenCV", cv2.__version__, "numpy", numpy.__version__)
PY
catkin_make -j"${JOBS:-4}" "$@"
