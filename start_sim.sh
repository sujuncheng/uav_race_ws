#!/usr/bin/env bash
# Each run is a separate local ROS graph. Only the display socket crosses the /tmp mount.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
usage() {
    cat <<'HELP'
bash start_sim.sh [--layout A|B|C] [--seed N] [--objects FILE] [--config FILE]
    不带模式参数       快速 ROS 运动学仿真
    --gui              PX4 SITL + Gazebo 窗口，自动跑任务
    --headless | --sitl  PX4 SITL + Gazebo 后台仿真
    --world-only       只打开 Gazebo 场地，无飞控，可配 --headless
    --generate-only    只生成 world、贴图和场景快照
    --keep-open        任务降落后保留窗口，关窗结束
    --fault FAULT      仅限快速仿真，支持 camera|takeover|abort
HELP
}

field_args=()
mode=fast
gui=auto
keep=false
fault=none
while (( $# )); do
    case "$1" in
        --config|--objects|--layout|--seed)
            [[ -n "${2:-}" ]] || { usage; exit 2; }
            field_args+=("$1" "$2"); shift ;;
        --gui) gui=true ;;
        --headless) gui=false ;;
        --world-only|--generate-only|--sitl)
            [[ "$mode" == fast || "$mode" == "$1" ]] || { usage; exit 2; }
            mode="$1" ;;
        --keep-open) keep=true ;;
        --fault) fault="${2:?}"; shift ;;
        --help|-h) usage; exit 0 ;;
        *) echo "未知选项 $1" >&2; usage; exit 2 ;;
    esac
    shift
done
case "$fault" in
    none|camera|takeover|abort) ;;
    *) echo "不支持的故障选项 $fault" >&2; exit 2 ;;
esac
if [[ "$mode" == fast && "$fault" == none && ( "$gui" != auto || "$keep" == true ) ]]; then mode=--sitl; fi
if [[ "$gui" == auto ]]; then
    gui=false
    if [[ "$mode" == --world-only || "$keep" == true ]]; then gui=true; fi
fi
if [[ "$keep" == true && ( "$gui" != true || "$mode" != --sitl ) ]] ||
   [[ "$fault" != none && ( "$mode" != fast || "$gui" == true ) ]] ||
   [[ "$mode" == --generate-only && "$gui" == true ]]; then
    usage; exit 2
fi
if [[ "$gui" == true && ( -z "${DISPLAY:-}" || ! -d /tmp/.X11-unix ) ]]; then
    echo "未发现本地 X11 显示，请启用 WSLg 或改用 --headless" >&2; exit 2
fi
if [[ "$mode" != --generate-only ]]; then
    [[ -r devel/setup.bash ]] || { echo "请先运行 bash build.sh" >&2; exit 2; }
    source devel/setup.bash
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
mkdir -p logs
run="$(mktemp -d "$PWD/logs/sim_$(date +%Y%m%d_%H%M%S)_XXXX")"
echo "日志 $run"
python3 scripts/scene.py "$run" "${field_args[@]}"
if [[ "$mode" == --generate-only ]]; then exit 0; fi

unset ROS_HOSTNAME ROS_NAMESPACE http_proxy https_proxy all_proxy HTTP_PROXY HTTPS_PROXY ALL_PROXY
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_HOME="$run/ros" ROS_LOG_DIR="$run/ros/log"
mkdir -p "$ROS_LOG_DIR"
case "$mode" in
    fast) launch=(sim.launch "fault:=$fault") ;;
    --world-only) launch=(world.launch "gui:=$gui") ;;
    --sitl)
        px4="${PX4_ROOT:-$HOME/PX4-Autopilot}"
        classic="$px4/Tools/simulation/gazebo-classic"
        build="$px4/build/px4_sitl_default"
        [[ -x "$build/bin/px4" && -r "$build/build_gazebo-classic/libgazebo_mavlink_interface.so" &&
           -r "$build/build_gazebo-classic/libgazebo_lidar_plugin.so" &&
           -r "$classic/sitl_gazebo-classic/models/lidar/model.sdf" ]] || {
            echo "未找到 PX4 SITL 和 Gazebo Classic 插件，请检查 PX4_ROOT" >&2; exit 2; }
        python3 scripts/add_range.py "$classic/sitl_gazebo-classic/models/iris/iris.sdf" "$run/iris.sdf"
        source "$classic/setup_gazebo.bash" "$px4" "$build" >/dev/null
        export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$px4:$classic/sitl_gazebo-classic"
        rospack find uav_sim >/dev/null
        export PX4_PARAM_EKF2_RNG_POS_X=0.28 PX4_PARAM_EKF2_RNG_POS_Z=-0.22
        export PX4_PARAM_MPC_THR_HOVER=0.706
        export PX4_PARAM_MPC_LAND_SPEED=0.6 PX4_PARAM_MPC_LAND_CRWL=0.30
        read -r x y < "$run/spawn.txt"
        launch=(sitl.launch "gui:=$gui" "keep_open:=$keep" "x:=$x" "y:=$y") ;;
esac
export GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11355 GAZEBO_MODEL_DATABASE_URI=""
export PYTHONPATH="$(python3 -m site --user-site):$PYTHONPATH"
if [[ -z "${XAUTHORITY:-}" && -f "$HOME/.Xauthority" ]]; then export XAUTHORITY="$HOME/.Xauthority"; fi
export HOME="$run" V9_GUI="$gui" V9_ISOLATED=race
if [[ "$gui" == true ]]; then
    mkdir -p "$run/.gazebo"
    printf '[geometry]\nx=25\ny=25\nwidth=1240\nheight=790\n' >"$run/.gazebo/gui.ini"
fi

# Isolate PX4 sockets, ROS master, Gazebo transport and the PID tree.
unshare -Urnpfm --kill-child --mount-proc --propagation private \
    bash scripts/sim_session.sh "${launch[@]}" "log_dir:=$run" 2>&1 | tee "$run/launch.log"
if [[ "$mode" != --world-only ]]; then
    python3 scripts/review.py "$run" --fault "$fault"
fi
