#!/bin/sh
#==============================================================================
# probe.sh : 在板子上跑显示探针, 判断"大屏黑屏"根因
#   用法(板子上, root/Ctrl+Alt+F3 控制台):
#     cd /userdata/ADAS_sw_test
#     make ui_probe
#     systemctl stop lightdm          # 先腾出显卡
#     sh kiosk/probe.sh
#   每个模式跑 8 秒, 请同时观察屏幕 + 记下终端打印的 fps
#==============================================================================
cd /userdata/ADAS_sw_test || exit 1

if [ ! -x ./ui_probe ]; then
    echo "先编译: make ui_probe"
    exit 1
fi

echo "--- 显示连接器(找 HDMI / DSI) ---"
ls /sys/class/drm/ 2>/dev/null

export QT_QPA_PLATFORM=eglfs
export QT_QPA_EGLFS_INTEGRATION=eglfs_kms
export QT_QPA_EGLFS_HIDECURSOR=1

for m in raster mixed gl; do
    echo ""
    echo "=============== MODE: $m  (看屏幕 + 记 fps) ==============="
    ./ui_probe "$m" 8
done

echo ""
echo "=============== 完成, 把上面完整输出发回 ==============="
echo "若三个模式都黑屏, 再试指定 HDMI 输出(名字按 ls /sys/class/drm 结果):"
echo "  cat > /tmp/kms.json <<'EOF'"
echo '  { "device": "/dev/dri/card0", "outputs": [ { "name": "HDMI-A-1", "mode": "1920x1080" } ] }'
echo "  EOF"
echo "  QT_QPA_EGLFS_KMS_CONFIG=/tmp/kms.json QT_QPA_EGLFS_ALWAYS_SET_MODE=1 ./ui_probe raster 8"
