#!/bin/sh
#==============================================================================
# install_kiosk.sh : 在板子上把 ADAS 设成"开机自启(专机模式, 不启桌面)"
#   用法(板子上, root):
#     sh /userdata/ADAS_sw_test/kiosk/install_kiosk.sh
#   想恢复桌面:
#     systemctl stop adas-kiosk ; systemctl enable --now lightdm
#==============================================================================
set -e
SRC=$(cd "$(dirname "$0")" && pwd)

echo "[1/5] 安装 systemd 服务 ..."
cp "$SRC/adas-kiosk.service" /etc/systemd/system/adas-kiosk.service
chmod 644 /etc/systemd/system/adas-kiosk.service

echo "[2/5] 关闭桌面(lightdm) 并设为开机不启动 ..."
systemctl stop    lightdm 2>/dev/null || true
systemctl disable lightdm 2>/dev/null || true

echo "[3/5] 启用 ADAS 自启服务 ..."
systemctl daemon-reload
systemctl enable adas-kiosk.service

echo "[4/5] 立即启动(全屏 UI 会出现在屏幕上) ..."
systemctl restart adas-kiosk.service

echo "[5/5] 完成。"
echo "  看日志:   journalctl -u adas-kiosk -f"
echo "  改参数:   编辑 /etc/systemd/system/adas-kiosk.service 里的 ExecStart/Environment"
echo "  回桌面:   systemctl stop adas-kiosk ; systemctl enable --now lightdm"
