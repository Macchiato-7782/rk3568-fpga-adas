#!/bin/sh
#==============================================================================
# install_kiosk_wayland.sh : ADAS 设为 "Weston(Wayland) 开机自启专机模式"
#   前提: kiosk/weston_validate.sh 的 probe 已通过 (raster/gl 均出画面)
#   用法(板子上, root):
#     sh kiosk/install_kiosk_wayland.sh [模式] [应用]
#       模式: 默认 1920x1080 (大屏/2K 屏按 1080 输出); 小测试屏可传 1024x600
#       应用: 默认 ./adas (CPU版, 稳); 传 ./adas_gl 则用 GPU 版
#   回滚:
#     systemctl disable --now weston.service adas-kiosk-wayland.service
#     systemctl enable  --now adas-kiosk.service
#==============================================================================
set -e
SRC=$(cd "$(dirname "$0")" && pwd)
MODE="${1:-1920x1080}"
APPBIN="${2:-./adas}"
APPBIN="${APPBIN#./}"

echo "[1/5] 写 weston 配置 /etc/xdg/weston/weston.ini (输出 HDMI-A-1 @ $MODE; DSI 竖屏关闭)"
mkdir -p /etc/xdg/weston
cat > /etc/xdg/weston/weston.ini <<EOF
[core]
idle-time=0
[shell]
panel-position=none
background-color=0xFF000000
[output]
name=HDMI-A-1
mode=$MODE
[output]
name=DSI-1
mode=off
EOF

echo "[2/5] 安装 systemd 服务 (weston + adas-kiosk-wayland, 应用=$APPBIN)"
cp "$SRC/weston.service" /etc/systemd/system/weston.service
sed "s|^ExecStart=/userdata/ADAS_sw_test/adas |ExecStart=/userdata/ADAS_sw_test/$APPBIN |" \
    "$SRC/adas-kiosk-wayland.service" > /etc/systemd/system/adas-kiosk-wayland.service
chmod 644 /etc/systemd/system/weston.service /etc/systemd/system/adas-kiosk-wayland.service

echo "[3/5] 停用旧 kiosk(eglfs) 与桌面"
systemctl stop adas-kiosk 2>/dev/null || true
systemctl disable adas-kiosk 2>/dev/null || true
systemctl stop lightdm 2>/dev/null || true
systemctl disable lightdm 2>/dev/null || true

echo "[4/5] 启用并启动新 kiosk"
systemctl daemon-reload
systemctl enable weston.service adas-kiosk-wayland.service
systemctl restart weston.service
sleep 2
systemctl restart adas-kiosk-wayland.service

echo "[5/5] 完成。全屏 UI 应已出现在屏幕上。"
echo "  看日志: journalctl -u weston -u adas-kiosk-wayland -f"
echo "  改模式: 编辑 /etc/xdg/weston/weston.ini 的 mode= 后 systemctl restart weston"
