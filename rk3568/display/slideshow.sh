#!/bin/bash
# slideshow.sh : 启动 1.9" ST7789 循环播放 (开机自启; 无 spidev 时静默退出)
# 用法: bash slideshow.sh [A|B]
cd /userdata/display || exit 0
bash /userdata/display/bind_spidev2.sh >/dev/null 2>&1
ls /dev/spidev* >/dev/null 2>&1 || exit 0
pgrep -f "slideshow.py" >/dev/null 2>&1 && exit 0
exec python3 /userdata/display/slideshow.py "${1:-A}" >> /tmp/display.log 2>&1
