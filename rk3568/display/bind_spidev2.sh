#!/bin/bash
# bind_spidev2.sh : 把 SPI2 (fe630000) 从 mcp2515(CAN) 抢给 spidev -> /dev/spidev2.0
# 1.9" 屏走 40P 的 SPI2; 车控走串口, CAN 未使用
# 用法: bash bind_spidev2.sh
DEV=spi2.0
DEV_DIR=/sys/bus/spi/devices/$DEV

# 开机早期 SPI 设备可能还没枚举出来: 最多等 20 秒
for _ in $(seq 1 40); do
    [ -e "$DEV_DIR" ] && break
    sleep 0.5
done
[ -e "$DEV_DIR" ] || { echo "无 $DEV 设备(SPI2 未启用?)"; exit 1; }
if [ -e /dev/spidev2.0 ]; then
    echo "/dev/spidev2.0 已存在"
    exit 0
fi

# 解绑当前驱动(通常是 mcp2515)
DRV=$(basename "$(readlink -f "$DEV_DIR/driver" 2>/dev/null)" 2>/dev/null)
if [ -n "$DRV" ] && [ -e "/sys/bus/spi/drivers/$DRV/unbind" ]; then
    echo "$DEV" > "/sys/bus/spi/drivers/$DRV/unbind" 2>/dev/null
    echo "已解绑驱动: $DRV"
fi

echo spidev > "$DEV_DIR/driver_override" 2>/dev/null
echo "$DEV" > /sys/bus/spi/drivers_probe 2>/dev/null
sleep 0.3

if [ -e /dev/spidev2.0 ]; then
    echo "OK: /dev/spidev2.0 已创建"
else
    echo "失败: /dev/spidev2.0 未出现"
    exit 1
fi
