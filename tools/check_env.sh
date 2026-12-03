#!/usr/bin/env bash
# 只做环境体检，不改任何东西。适合怀疑"是不是少装了东西"时先跑一下。
#
#   ./tools/check_env.sh
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$REPO_ROOT/ros2_ws"

ok()   { printf '  \033[32m✓\033[0m %s\n' "$1"; }
warn() { printf '  \033[33m!\033[0m %s\n' "$1"; }
bad()  { printf '  \033[31m✗\033[0m %s\n' "$1"; }
head_() { printf '\n\033[1m%s\033[0m\n' "$1"; }

head_ "系统"
printf '  %s\n' "$(uname -srm)"
printf '  %s\n' "$(. /etc/os-release 2>/dev/null && echo "$PRETTY_NAME")"
printf '  python %s\n' "$(python3 --version 2>&1 | awk '{print $2}')"
printf '  gcc %s\n' "$(gcc --version 2>/dev/null | head -1 | awk '{print $NF}' || echo '未安装')"

head_ "ROS 2"
if [ -f /opt/ros/humble/setup.bash ]; then
    ok "ROS 2 Humble 已安装"
    # shellcheck disable=SC1091
    . /opt/ros/humble/setup.bash
    printf '  RMW_IMPLEMENTATION=%s\n' "${RMW_IMPLEMENTATION:-默认}"
else
    bad "没有 /opt/ros/humble —— 未安装 ROS 2 Humble"
fi

head_ "外部包（/opt/ros/humble 提供，不在仓库里）"
for pkg in slam_toolbox nav2_bringup nav2_map_server nav2_amcl nav2_controller \
           nav2_planner nav2_behaviors nav2_bt_navigator \
           nav2_regulated_pure_pursuit_controller robot_localization \
           imu_filter_madgwick joy robot_state_publisher tf2_ros; do
    if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then ok "$pkg"; else bad "$pkg 缺失"; fi
done

head_ "本仓库包"
if [ -f "$WS/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    . "$WS/install/setup.bash"
    ok "工作空间已编译"
else
    warn "工作空间未编译：cd $WS && colcon build --symlink-install"
fi
for pkg in robot_bringup robot_description robot_teleop serial_bridge_mcu lslidar_driver lslidar_msgs; do
    if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then ok "$pkg"; else warn "$pkg 未找到（未编译？）"; fi
done

head_ "硬件节点"
if [ -e /dev/ttyS1 ]; then ok "/dev/ttyS1"; else bad "/dev/ttyS1 不存在"; fi
if id -nG "$USER" 2>/dev/null | tr ' ' '\n' | grep -qx dialout; then ok "dialout 组"; else bad "用户不在 dialout 组"; fi
RADAR="$(find /dev/serial/by-id -maxdepth 1 -name 'usb-1a86_*' 2>/dev/null | head -1)"
if [ -n "$RADAR" ]; then ok "雷达：$RADAR"; else warn "雷达未插（usb-1a86_*）"; fi
if ls /dev/input/js* >/dev/null 2>&1; then ok "手柄设备 $(ls /dev/input/js* | tr '\n' ' ')"; else warn "没有 /dev/input/js*（手柄未连）"; fi

head_ "地图"
if ls "$HOME"/maps/*.yaml >/dev/null 2>&1; then
    for y in "$HOME"/maps/*.yaml; do
        p="${y%.yaml}.pgm"
        if [ -f "$p" ]; then ok "$(basename "$y")"; else bad "$(basename "$y") 缺少同名 pgm"; fi
    done
else
    warn "~/maps 下没有地图"
fi

head_ "固件工程"
if [ -f "$REPO_ROOT/firmware/keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx" ]; then
    ok "Keil 工程文件在"
else
    bad "找不到 firmware/keil/*.uvprojx"
fi
if [ -f "$REPO_ROOT/firmware/ti_msp_dl_config.h" ]; then
    ok "ti_msp_dl_config.h 在（SysConfig 生成过）"
else
    warn "ti_msp_dl_config.h 不在（需要 Keil 里跑一次 SysConfig）"
fi
echo
