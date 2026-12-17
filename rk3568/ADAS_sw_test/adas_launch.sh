#!/bin/bash
#==============================================================================
# adas_launch.sh : ADAS 桌面图标启动器 (root 桌面 / 终端均可)
#   1) 装载 PCIe 驱动 (已装则跳过; 自动尝试 3 个常见路径)
#   2) 启动语音服务 /userdata/voice/run.sh (未运行则拉起; 二进制内亦有自启)
#   3) cd 到程序目录并启动 ./adas --src pcie, 日志追加 /userdata/adas.log
#   用法: 双击桌面 "ADAS 智能辅助驾驶" 图标, 或终端 bash adas_launch.sh
#==============================================================================
APP=/userdata/ADAS_sw_test
LOG=/userdata/adas.log

# 日志超 5MB 时只保留最近 500 行
if [ -f "$LOG" ] && [ "$(stat -c%s "$LOG" 2>/dev/null || echo 0)" -gt 5242880 ]; then
    tail -n 500 "$LOG" > "$LOG.tmp" && mv "$LOG.tmp" "$LOG"
fi

# ---- 1) PCIe 驱动 ----
if ! lsmod | grep -q pango_pci_driver; then
    INSMOD=$(command -v insmod || echo /sbin/insmod)
    # 优先加载最新重编的驱动(0x190/0x1A0 窗口版); 逐个尝试直到成功
    # (旧版: 第一个存在的 .ko 装失败就 break, 不再试后续路径 -> 已修)
    for d in /userdata/mycode/driver/pango_pci_driver.ko \
             "$APP/pango_pci_driver.ko" \
             /home/linaro/PEIe_test/RK3568_PCIe/pango_pci_driver.ko ; do
        [ -f "$d" ] || continue
        echo "[$(date '+%F %T')] insmod $d" >>"$LOG"
        if "$INSMOD" "$d" >>"$LOG" 2>&1; then
            echo "[$(date '+%F %T')] 驱动装载成功: $d" >>"$LOG"
            break
        else
            echo "[$(date '+%F %T')] insmod 失败: $d (尝试下一个路径)" >>"$LOG"
        fi
    done
    lsmod | grep -q pango_pci_driver || \
        echo "[$(date '+%F %T')] 警告: 驱动未装载 (所有路径均失败或不存在)" >>"$LOG"
fi

# ---- 1.5) 语音服务 (未运行则启动; 二进制内亦有自启, 此处显式兜底) ----
if ! pgrep -f '[v]oice_service.py' >/dev/null 2>&1; then
    if [ -f /userdata/voice/run.sh ]; then
        echo "[$(date '+%F %T')] 启动语音服务 /userdata/voice/run.sh" >>"$LOG"
        nohup bash /userdata/voice/run.sh >>"$LOG" 2>&1 &
        sleep 1
    else
        echo "[$(date '+%F %T')] 未找到 /userdata/voice/run.sh, 跳过语音服务" >>"$LOG"
    fi
fi

# ---- 2) 启动程序 ----
cd "$APP" || { echo "[$(date '+%F %T')] 找不到目录 $APP" >>"$LOG"; exit 1; }
export LD_LIBRARY_PATH="$APP/lib:$LD_LIBRARY_PATH"
echo "[$(date '+%F %T')] ===== 启动 ADAS (--src pcie) =====" >>"$LOG"
exec ./adas --src pcie >>"$LOG" 2>&1
