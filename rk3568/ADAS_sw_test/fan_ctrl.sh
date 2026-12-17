#!/bin/bash
#==============================================================================
# fan_ctrl.sh : GM-3568JHF 风扇诊断/启用
#   硬件: 底板 JP6 4pin (1=FAN VCC, 2=PWM, 3=IO/TACH, 4=GND)
#         控制: FAN_EN = PWM0_M0 (SoC AH26) = GPIO0_B7 = 全局 gpio 15
#         本板 PWM0 = fdd70000.pwm = /sys/class/pwm/pwmchip0
#   用法:
#     sudo bash fan_ctrl.sh          # 只诊断
#     sudo bash fan_ctrl.sh --on     # 尝试打开 (温控 / PWM0 / gpio15)
#     sudo bash fan_ctrl.sh --off    # 关闭 (PWM0 占空比 0 / gpio15 低)
#==============================================================================
MODE="${1:-}"
PWM=/sys/class/pwm/pwmchip0/pwm0

echo "== 板型/内核 =="
tr -d '\0' < /proc/device-tree/model 2>/dev/null; echo
uname -a

echo
echo "== 设备树 fan 节点 =="
find /proc/device-tree -iname '*fan*' 2>/dev/null | head -20

echo
echo "== thermal cooling 设备 =="
FANCOOL=""
for c in /sys/class/thermal/cooling_device*; do
    [ -e "$c" ] || continue
    ty=$(cat "$c/type" 2>/dev/null)
    echo "$c type=$ty cur=$(cat $c/cur_state 2>/dev/null) max=$(cat $c/max_state 2>/dev/null)"
    case "$ty" in *fan*|*Fan*|*FAN*) FANCOOL="$c" ;; esac
done

echo
echo "== 温度 =="
for z in /sys/class/thermal/thermal_zone*; do
    [ -e "$z" ] || continue
    echo "$z type=$(cat $z/type 2>/dev/null) temp=$(cat $z/temp 2>/dev/null)"
done

echo
echo "== PWM 别名 =="
for a in /proc/device-tree/aliases/pwm*; do
    [ -e "$a" ] && echo "$(basename "$a") -> $(tr -d '\0' < "$a")"
done
for ch in /sys/class/pwm/pwmchip*; do
    [ -e "$ch" ] || continue
    echo "$ch npwm=$(cat $ch/npwm 2>/dev/null) node=$(readlink -f $ch/device/of_node 2>/dev/null)"
done

echo
echo "== PWM0 (pwmchip0) 状态 =="
if [ -d "$PWM" ]; then
    echo "period=$(cat $PWM/period 2>/dev/null) duty=$(cat $PWM/duty_cycle 2>/dev/null) enable=$(cat $PWM/enable 2>/dev/null)"
else
    echo "未 export (正常; --on 时再 export)"
fi

echo
echo "== GPIO0_B7(pin15) pinmux =="
grep -n -A2 -e 'pin 15 ' -e 'gpio0-15' /sys/kernel/debug/pinctrl/*/pinmux-pins 2>/dev/null | head -12
ls /sys/class/gpio/gpio15 2>/dev/null && echo "gpio15 已导出"

echo
echo "== 风扇口电压提醒 =="
echo "JP6 1脚是风扇 VCC(经 MOS 开关). --on 后用万用表量 1-4 脚: 12V 就配 12V 风扇, 5V 就配 5V 风扇"

if [ -n "$FANCOOL" ]; then
    echo
    echo "== 温控风扇: $FANCOOL =="
    if [ "$MODE" = "--on" ]; then
        mx=$(cat "$FANCOOL/max_state" 2>/dev/null); [ -z "$mx" ] && mx=1
        echo "$mx" > "$FANCOOL/cur_state" && echo "已强制 cur_state=$mx"
    elif [ "$MODE" = "--off" ]; then
        echo 0 > "$FANCOOL/cur_state" && echo "已恢复自动(cur_state=0)"
    else
        echo "温度到阈值才转; 强制测试: sudo bash $0 --on"
    fi
    exit 0
fi

case "$MODE" in
--on)
    echo
    echo "== 1) GPIO0_B7 (gpio15) 拉高 (与之前能用的状态一致) =="
    [ -d /sys/class/gpio/gpio15 ] || echo 15 > /sys/class/gpio/export 2>/dev/null
    if [ -d /sys/class/gpio/gpio15 ]; then
        echo out > /sys/class/gpio/gpio15/direction 2>/dev/null
        echo 1   > /sys/class/gpio/gpio15/value     2>/dev/null
        echo "gpio15=$(cat /sys/class/gpio/gpio15/value 2>/dev/null)"
    else
        echo "gpio15 导出失败"
    fi

    echo
    echo "== 2) PWM0 (pwmchip0) 25kHz 100% =="
    for i in 1 2 3 4 5; do [ -d /sys/class/pwm/pwmchip0 ] && break; sleep 1; done   # 开机等 pwmchip 就绪
    [ -d "$PWM" ] || echo 0 > /sys/class/pwm/pwmchip0/export 2>/dev/null
    if [ -d "$PWM" ]; then
        echo 0 > "$PWM/enable" 2>/dev/null
        [ -w "$PWM/polarity" ] && echo normal > "$PWM/polarity" 2>/dev/null   # 防止反相: 100%=高
        echo 40000 > "$PWM/period"      2>/dev/null
        echo 40000 > "$PWM/duty_cycle"  2>/dev/null
        echo 1     > "$PWM/enable"      2>/dev/null
        echo "pwmchip0/pwm0: period=$(cat $PWM/period 2>/dev/null) duty=$(cat $PWM/duty_cycle 2>/dev/null) enable=$(cat $PWM/enable 2>/dev/null) polarity=$(cat $PWM/polarity 2>/dev/null)"
    else
        echo "pwmchip0/pwm0 export 失败(被占用)"
    fi

    echo
    echo "== 当前 pin15 复用 =="
    grep -n -A1 -e 'pin 15 ' /sys/kernel/debug/pinctrl/*/pinmux-pins 2>/dev/null | head -4
    echo
    echo "现在量 JP6 1脚-4脚: 12V -> 12V 风扇; 5V -> 5V 风扇; 0V -> 把上面输出发我"
    ;;
--gpio)
    echo
    echo "== GPIO0_B7 (FAN_EN) 拉高, 不用 PWM (开机自启用) =="
    if [ -d "$PWM" ]; then
        echo 0 > "$PWM/enable" 2>/dev/null
        echo 0 > /sys/class/pwm/pwmchip0/unexport 2>/dev/null
        echo "已释放 PWM0"
    fi
    [ -d /sys/class/gpio/gpio15 ] || echo 15 > /sys/class/gpio/export 2>/dev/null
    if [ -d /sys/class/gpio/gpio15 ]; then
        echo out > /sys/class/gpio/gpio15/direction 2>/dev/null
        echo 1   > /sys/class/gpio/gpio15/value     2>/dev/null
        echo "gpio15=$(cat /sys/class/gpio/gpio15/value 2>/dev/null)"
    else
        echo "gpio15 导出失败"
    fi
    grep 'pin 15 ' /sys/kernel/debug/pinctrl/*/pinmux-pins 2>/dev/null | head -1
    # 若引脚仍被 pwm0 占用(GPIO 驱动不了), 用 PWM 输出高; 注意极性
    if grep -q 'pin 15 .*pwm0' /sys/kernel/debug/pinctrl/*/pinmux-pins 2>/dev/null; then
        echo "引脚仍为 pwm0 -> 用 PWM 输出高"
        for i in 1 2 3 4 5; do [ -d /sys/class/pwm/pwmchip0 ] && break; sleep 1; done
        [ -d "$PWM" ] || echo 0 > /sys/class/pwm/pwmchip0/export 2>/dev/null
        if [ -d "$PWM" ]; then
            echo 0 > "$PWM/enable" 2>/dev/null
            pol=$(cat "$PWM/polarity" 2>/dev/null)
            echo 40000 > "$PWM/period" 2>/dev/null
            if [ "$pol" = "inversed" ]; then echo 0 > "$PWM/duty_cycle"; else echo 40000 > "$PWM/duty_cycle"; fi
            echo 1 > "$PWM/enable" 2>/dev/null
            echo "pwm: duty=$(cat $PWM/duty_cycle 2>/dev/null) polarity=$(cat $PWM/polarity 2>/dev/null) enable=$(cat $PWM/enable 2>/dev/null)"
        fi
    fi
    ;;
--off)
    echo
    if [ -d "$PWM" ]; then
        echo 0 > "$PWM/duty_cycle" 2>/dev/null
        echo 0 > "$PWM/enable"     2>/dev/null
        echo "PWM0 已关"
    fi
    [ -d /sys/class/gpio/gpio15 ] && echo 0 > /sys/class/gpio/gpio15/value && echo "gpio15=0"
    ;;
*)
    if [ -d "$PWM" ]; then
        echo
        echo "PWM0 当前: period=$(cat $PWM/period) duty=$(cat $PWM/duty_cycle) enable=$(cat $PWM/enable)"
    fi
    ;;
esac
