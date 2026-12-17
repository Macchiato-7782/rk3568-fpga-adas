#!/bin/bash
# gpio_cleanup.sh : 释放所有 sysfs 导出的 GPIO (把它们还给内核, 避免复位/片选等被拉死)
for n in $(seq 0 159); do
    echo "$n" > /sys/class/gpio/unexport 2>/dev/null
done
echo "GPIO 已全部释放 (当前导出: $(ls /sys/class/gpio | grep -c '^gpio[0-9]'))"
