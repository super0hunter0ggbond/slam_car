#!/usr/bin/env bash
# 香橙派侧一键环境搭建：装 ROS 2 依赖 → colcon build → 自检。
#
#   cd ~/slam_car && ./tools/setup_pi.sh
#   ./tools/setup_pi.sh --no-build        # 只装依赖
#
# 需要 sudo（只在缺包时才会调用 apt）。
set -uo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$REPO_ROOT/ros2_ws"
ROS_DISTRO_EXPECTED="humble"
DO_BUILD=1

for arg in "$@"; do
    case "$arg" in
        --no-build) DO_BUILD=0 ;;
        -h|--help) sed -n '2,9p' "$0"; exit 0 ;;
        *) echo "未知参数：$arg" >&2; exit 2 ;;
    esac
done

ok()   { printf '  \033[32m✓\033[0m %s\n' "$1"; }
warn() { printf '  \033[33m!\033[0m %s\n' "$1"; }
bad()  { printf '  \033[31m✗\033[0m %s\n' "$1"; }
step() { printf '\n\033[1m== %s ==\033[0m\n' "$1"; }

# ── 1. 前置检查 ────────────────────────────────────────────────
step "1/4 前置检查"

if [ ! -f "/opt/ros/$ROS_DISTRO_EXPECTED/setup.bash" ]; then
    bad "没找到 /opt/ros/$ROS_DISTRO_EXPECTED —— 先按 docs/02-环境搭建.md §2 安装 ROS 2 Humble"
    exit 1
fi
ok "ROS 2 $ROS_DISTRO_EXPECTED 已安装"
# shellcheck disable=SC1090
. "/opt/ros/$ROS_DISTRO_EXPECTED/setup.bash"

if ! command -v colcon >/dev/null 2>&1; then
    bad "没有 colcon，先装：sudo apt install python3-colcon-common-extensions"
    exit 1
fi
ok "colcon $(colcon version-check 2>/dev/null | head -1 || echo '可用')"

if id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
    ok "用户在 dialout 组（可访问 /dev/ttyS1 与雷达串口）"
else
    warn "当前用户不在 dialout 组：sudo usermod -aG dialout $USER 然后重新登录"
fi

# ── 2. 依赖包 ──────────────────────────────────────────────────
step "2/4 检查并安装 apt 依赖"

REQUIRED=(
    ros-humble-slam-toolbox
    ros-humble-navigation2
    ros-humble-nav2-bringup
    ros-humble-nav2-rviz-plugins
    ros-humble-nav2-regulated-pure-pursuit-controller
    ros-humble-robot-localization
    ros-humble-imu-filter-madgwick
    ros-humble-diagnostic-updater
    ros-humble-pcl-conversions
    ros-humble-joy
    ros-humble-robot-state-publisher
    ros-humble-tf2-ros
    libpcap-dev
    libpcl-dev
    python3-serial
)

missing=()
unknown=()
for pkg in "${REQUIRED[@]}"; do
    if dpkg -s "$pkg" >/dev/null 2>&1; then
        continue
    fi
    if apt-cache show "$pkg" >/dev/null 2>&1; then
        missing+=("$pkg")
    else
        unknown+=("$pkg")
    fi
done

for pkg in "${unknown[@]}"; do
    warn "apt 源里没有 $pkg（源没更新？ROS 源没配？），跳过"
done

if [ ${#missing[@]} -eq 0 ]; then
    ok "依赖齐全（${#REQUIRED[@]} 个包）"
else
    echo "  缺 ${#missing[@]} 个：${missing[*]}"
    sudo apt update
    if sudo apt install -y "${missing[@]}"; then
        ok "依赖安装完成"
    else
        bad "apt 安装失败，看上面的报错；可能是某个包名在你的系统上不同"
        exit 1
    fi
fi

# ── 3. 编译 ────────────────────────────────────────────────────
if [ "$DO_BUILD" -eq 1 ]; then
    step "3/4 编译工作空间"
    cd "$WS" || exit 1
    if colcon build --symlink-install; then
        ok "colcon build 成功"
    else
        bad "编译失败，看上面的报错；对照 docs/02-环境搭建.md §3 的报错表"
        exit 1
    fi
    # shellcheck disable=SC1091
    . "$WS/install/setup.bash"
else
    step "3/4 跳过编译（--no-build）"
    [ -f "$WS/install/setup.bash" ] && . "$WS/install/setup.bash"
fi

# ── 4. 自检 ────────────────────────────────────────────────────
step "4/4 自检"

FAIL=0
for pkg in robot_bringup robot_description robot_teleop serial_bridge_mcu \
           lslidar_driver lslidar_msgs slam_toolbox nav2_bringup robot_localization; do
    if ros2 pkg prefix "$pkg" >/dev/null 2>&1; then
        ok "$pkg"
    else
        bad "$pkg 找不到"
        FAIL=1
    fi
done

if [ -e /dev/ttyS1 ]; then ok "/dev/ttyS1 存在"; else warn "/dev/ttyS1 不存在（香橙派没启用 UART？见 docs/01 §3）"; fi

RADAR="$(find /dev/serial/by-id -maxdepth 1 -name 'usb-1a86_*' 2>/dev/null | head -1)"
if [ -n "$RADAR" ]; then
    ok "雷达串口：$RADAR"
    CUR="$(grep -oP '(?<=serial_port_: ).*' \
        "$WS/src/Lslidar_ROS2_driver/lslidar_driver/params/lsx10.yaml" 2>/dev/null | head -1)"
    if [ "$CUR" != "$RADAR" ]; then
        warn "lsx10.yaml 里写的是 $CUR"
        warn "把 serial_port_ 改成上面这个，再 colcon build --packages-select lslidar_driver"
    fi
else
    warn "没发现雷达（usb-1a86_*）。插上雷达再跑一次本脚本"
fi

if ls "$HOME"/maps/*.yaml >/dev/null 2>&1; then
    ok "地图："; ls "$HOME"/maps/*.yaml | sed 's/^/      /'
else
    warn "~/maps 下没有地图。建图后保存：ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map"
fi

echo
if [ "$FAIL" -eq 0 ]; then
    printf '\033[32m环境就绪。\033[0m 下一步：\n'
    echo "  source $WS/install/setup.bash"
    echo "  ros2 launch robot_bringup slam.launch.py rviz:=true"
else
    printf '\033[31m有检查项未通过，见上方 ✗。\033[0m 排查：docs/10-故障排查.md §1\n'
    exit 1
fi
