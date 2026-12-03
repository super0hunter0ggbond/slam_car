#!/usr/bin/env bash
# 把仓库里的 firmware/ 铺进 TI MSPM0 SDK 根目录（Linux / WSL 版）。
#
#   ./tools/deploy_to_sdk.sh /opt/ti/mspm0_sdk_2_09_00_00 [仓库路径]
#
# 目标结构：<SDK>/firmware/keil/*.uvprojx
# 原因：Keil 的包含路径是 ..\..\source\...，syscfg.bat 还要向上找 .metadata/product.json。
set -euo pipefail

SDK="${1:-}"
REPO="${2:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"

die() { printf '\033[31m[!!]\033[0m %s\n' "$1" >&2; exit 1; }
ok()  { printf '  \033[32m[OK]\033[0m %s\n' "$1"; }

[ -n "$SDK" ] || die "用法：$0 <SDK 路径> [仓库路径]"
[ -d "$SDK" ] || die "SDK 目录不存在：$SDK"
SDK="$(cd "$SDK" && pwd)"

echo
echo "== 1/3 校验 SDK =="
[ -f "$SDK/.metadata/product.json" ] || die "找不到 $SDK/.metadata/product.json —— 这不是 MSPM0 SDK 根目录"
ok ".metadata/product.json"
[ -d "$SDK/source/ti/driverlib" ] || die "找不到 source/ti/driverlib —— SDK 不完整"
ok "source/ti/driverlib"

echo
echo "== 2/3 校验仓库 =="
[ -f "$REPO/firmware/empty.syscfg" ] || die "找不到 $REPO/firmware/empty.syscfg"
ok "firmware/empty.syscfg"
PROJ="$(find "$REPO/firmware/keil" -maxdepth 1 -name '*.uvprojx' | head -1)"
[ -n "$PROJ" ] || die "firmware/keil 下没有 .uvprojx"
ok "$(basename "$PROJ")"

echo
echo "== 3/3 同步到 $SDK/firmware =="
if command -v rsync >/dev/null 2>&1; then
    rsync -a --delete \
        --exclude 'Objects/' --exclude 'Listings/' --exclude '__pycache__/' --exclude '.git/' \
        --exclude '*.uvguix.*' --exclude '*.bak' --exclude '*.map' --exclude '*.log' \
        "$REPO/firmware/" "$SDK/firmware/"
else
    rm -rf "$SDK/firmware"
    mkdir -p "$SDK/firmware"
    cp -a "$REPO/firmware/." "$SDK/firmware/"
    rm -rf "$SDK/firmware/keil/Objects" "$SDK/firmware/keil/Listings"
    find "$SDK/firmware" -name '*.uvguix.*' -delete
    find "$SDK/firmware" -name '*.map' -delete
    find "$SDK/firmware" -name '*.log' -delete
fi
ok "已同步"

for f in keil/empty_LP_MSPM0G3507_nortos_keil.uvprojx empty.c ti_msp_dl_config.h app/pid_app.c syscfg.bat; do
    [ -e "$SDK/firmware/$f" ] || die "缺文件：$SDK/firmware/$f"
done
ok "关键文件齐全"

cat <<EOF

下一步：
  1) Keil 打开 $SDK/firmware/keil/$(basename "$PROJ")
  2) F7 编译（自动调用 syscfg.bat）
  3) SWD 烧录：PA19 SWDIO / PA20 SWCLK
  4) 上电后静止 3~5 秒等 IMU 校准，再插雷达

EOF
