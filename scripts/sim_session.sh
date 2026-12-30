#!/usr/bin/env bash
set -eo pipefail
[[ $$ == 1 && "${V9_ISOLATED:-}" == race ]] || { echo '请使用 start_sim.sh' >&2; exit 2; }
ip link set lo up
if [[ "$V9_GUI" == true ]]; then
    export QT_QPA_PLATFORM=xcb QT_X11_NO_MITSHM=1
    mkdir -p "$HOME/x11"
    mount --bind /tmp/.X11-unix "$HOME/x11"
    if [[ "${XAUTHORITY:-}" == /tmp/* && -r "$XAUTHORITY" ]]; then exec 6<"$XAUTHORITY"; fi
else
    unset DISPLAY WAYLAND_DISPLAY
fi
mount -t tmpfs -o mode=1777,size=256m tmpfs /tmp
export XDG_CONFIG_HOME=/tmp/config XDG_CACHE_HOME=/tmp/cache
if [[ "$V9_GUI" == true ]]; then
    if [[ -r /proc/self/fd/6 && "${XAUTHORITY:-}" == /tmp/* ]]; then
        export XAUTHORITY=/tmp/v9.xauth
        (umask 077; cat <&6 >"$XAUTHORITY")
        exec 6<&-
    fi
    mkdir -p /tmp/.X11-unix
    mount --bind "$HOME/x11" /tmp/.X11-unix
    if command -v xdpyinfo >/dev/null; then
        xdpyinfo >/dev/null || { echo '无法连接 WSLg 显示' >&2; exit 2; }
    fi
fi
if [[ "$1" == world.launch || " $* " == *" keep_open:=true "* ]]; then
    exec roslaunch race_mission "$@"
fi
exec timeout --kill-after=5s 430s roslaunch race_mission "$@"
