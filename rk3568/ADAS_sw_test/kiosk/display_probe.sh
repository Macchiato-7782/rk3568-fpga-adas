#!/bin/sh
#==============================================================================
# display_probe.sh : 显示现状取证 (只读)
#   用法: 在两种状态下各跑一次
#     sh kiosk/display_probe.sh desk     # 正常桌面(横屏)时
#     sh kiosk/display_probe.sh weston   # weston(竖屏)时
#==============================================================================
TAG="${1:-now}"
echo "########## display_probe [$TAG] $(date '+%H:%M:%S') ##########"

echo "== [1] 连接器状态与支持的模式 =="
for c in /sys/class/drm/card0-*; do
    n=$(basename "$c")
    [ -f "$c/status" ] || continue
    echo "-- $n  status=$(cat "$c/status" 2>/dev/null)"
    head -8 "$c/modes" 2>/dev/null | sed 's/^/     /'
done

echo "== [2] DRM 当前实际分配(crtc/plane/模式, 前 60 行) =="
head -60 /sys/kernel/debug/dri/0/state 2>/dev/null || echo "(无 debugfs)"

echo "== [3] 进程 =="
echo "-- weston:";  pgrep -a weston  || echo "   (无)"
echo "-- adas:";    pgrep -a adas    || echo "   (无)"

echo "== [4] weston 输出详情(transform/scale/mode, 若工具在) =="
if pgrep -x weston >/dev/null 2>&1; then
    export XDG_RUNTIME_DIR=${XDG_RUNTIME_DIR:-/tmp/weston-rt}
    if command -v weston-info >/dev/null 2>&1; then
        weston-info 2>&1 | head -50
    elif command -v wayland-info >/dev/null 2>&1; then
        wayland-info 2>&1 | head -70
    else
        echo "(板子没有 weston-info / wayland-info)"
    fi
else
    echo "(weston 未运行)"
fi
echo "########## end [$TAG] ##########"
