#!/bin/sh
#==============================================================================
# kiosk/weston_validate.sh : Weston/Wayland 路线验证 (带止损, 不破坏现有配置)
#   前提: debs/ 目录已随工程拷到板子 (qtwayland5 / libqt5waylandclient5 [+libwayland-egl1])
#   用法(板子上, root):
#     cd /userdata/ADAS_sw_test
#     sh kiosk/weston_validate.sh install   # 步骤1 离线装 wayland 插件
#     sh kiosk/weston_validate.sh probe     # 步骤2 起 Weston + 探针 (raster 出画面=核心成功)
#     sh kiosk/weston_validate.sh app       # 步骤3 跑真 App 收 PACE
#     sh kiosk/weston_validate.sh stop      # 步骤4 收拾恢复
#   止损: probe 的 raster 若不出画面(试过 --tty=2 仍不行) -> 停止, 切路线B
#==============================================================================
set -u
APP=/userdata/ADAS_sw_test
cd "$APP" || exit 1
MODE="${1:-}"

RT=/tmp/weston-rt
INI=/tmp/weston.ini
export XDG_RUNTIME_DIR=$RT

install_step() {
    echo "== [install] 离线装 qtwayland5 (解包式, 不动 apt 状态) =="
    QT5P=/usr/lib/aarch64-linux-gnu/qt5/plugins
    WP=$APP/debs
    ls "$WP"/qtwayland5_*.deb "$WP"/libqt5waylandclient5_*.deb >/dev/null 2>&1 \
        || { echo "!! 缺 deb: 请确认 $WP/ 里有 qtwayland5_5.15.8-2_arm64.deb 和 libqt5waylandclient5_5.15.8-2_arm64.deb"; exit 2; }

    rm -rf /tmp/wlv && mkdir -p /tmp/wlv/qt5 /tmp/wlv/cli
    dpkg -x "$WP"/qtwayland5_*.deb /tmp/wlv/qt5 || exit 2
    dpkg -x "$WP"/libqt5waylandclient5_*.deb /tmp/wlv/cli || exit 2
    SRCLIB=/tmp/wlv/cli/usr/lib/aarch64-linux-gnu
    SRCQ5=/tmp/wlv/qt5/usr/lib/aarch64-linux-gnu/qt5/plugins

    cp -av "$SRCLIB"/libQt5WaylandClient.so.5* /usr/lib/aarch64-linux-gnu/ || exit 2
    mkdir -p "$QT5P/platforms"
    cp -av "$SRCQ5"/platforms/libqwayland-*.so "$QT5P/platforms/" || exit 2
    if [ -d "$SRCQ5/wayland-shell-integration" ]; then
        mkdir -p "$QT5P/wayland-shell-integration"
        cp -av "$SRCQ5"/wayland-shell-integration/* "$QT5P/wayland-shell-integration/" || exit 2
    fi
    if ! ldconfig -p | grep -q 'libwayland-egl\.so\.1'; then
        if ls "$WP"/libwayland-egl1_*.deb >/dev/null 2>&1; then
            echo "-- 补 libwayland-egl1 --"
            mkdir -p /tmp/wlv/egl && dpkg -x "$WP"/libwayland-egl1_*.deb /tmp/wlv/egl
            cp -av /tmp/wlv/egl/usr/lib/aarch64-linux-gnu/libwayland-egl.so* /usr/lib/aarch64-linux-gnu/
        else
            echo "!! 系统缺 libwayland-egl.so.1 且没带该 deb (GL 通道可能受影响)"
        fi
    fi
    ldconfig || true

    echo "-- 平台插件列表 --"
    ls "$QT5P/platforms/" | grep wayland || { echo "FAIL: wayland 插件未就位"; exit 3; }
    echo "PASS: wayland 平台插件已就位"
    if [ -x ./ui_probe ]; then
        echo "-- 冒烟(没有合成器时应当报连接失败, 而不是'找不到插件') --"
        QT_QPA_PLATFORM=wayland ./ui_probe raster 1 2>&1 | head -4
    else
        echo "(ui_probe 未构建, 跳过冒烟; probe 步骤会自动 make ui_probe)"
    fi
}

probe_step() {
    echo "== [probe] 起 Weston + 探针 =="
    systemctl stop adas-kiosk lightdm 2>/dev/null
    pkill -x weston 2>/dev/null || true
    pkill -x ui_probe 2>/dev/null || true
    # 等旧 weston 彻底退出并释放 DRM (最多 5s, 防竞态)
    i=0; while pgrep -x weston >/dev/null 2>&1 && [ "$i" -lt 25 ]; do sleep 0.2; i=$((i+1)); done
    sleep 1
    export XDG_RUNTIME_DIR=$RT
    mkdir -p $RT; chmod 700 $RT
    # 小测试屏=HDMI-A-1/1024x600; 接 2K 大屏时可改 WMODE=1920x1080
    WOUT="${WOUT:-HDMI-A-1}"; WMODE="${WMODE:-1024x600}"; WDIS="${WDIS:-DSI-1}"
    WDSIM="${WDSIM:-off}"     # DSI 处理: off=关闭(默认) | rotate-90 | rotate-270 (竖装面板转横用)
    {
        echo "[core]"
        echo "idle-time=0"
        echo "[output]"
        echo "name=$WOUT"
        echo "mode=$WMODE"
        echo "transform=normal"      # 强制横屏, 防面板旋转信息误报导致竖屏
        if [ "$WDSIM" != "keep" ]; then
            echo "[output]"
            echo "name=$WDIS"
            if [ "$WDSIM" = "off" ]; then echo "mode=off"; else echo "transform=$WDSIM"; fi
        fi
    } > $INI
    nohup weston --config=$INI --backend=drm-backend.so --tty="${WTTY:-1}" >/tmp/weston.log 2>&1 &
    sleep 3
    pgrep -x weston >/dev/null || {
        echo "FAIL: weston 未起来"
        echo "---- weston.log 头 40 行 ----"; head -40 /tmp/weston.log
        echo "---- weston.log 尾 20 行 ----"; tail -20 /tmp/weston.log
        exit 4
    }
    echo "weston 已启动 (output=$WOUT mode=$WMODE; $WDIS: $WDSIM)"
    export QT_QPA_PLATFORM=wayland
    [ -x ./ui_probe ] || { echo "-- 构建 ui_probe --"; make ui_probe || exit 6; }
    echo "--- [1/2] raster 探针 (出画面=核心成功) ---"
    ./ui_probe raster 6
    echo "--- [2/2] gl 探针 (GL 通道, 可选加分) ---"
    ./ui_probe gl 6
    echo ""
    echo "== 请记录: ①raster 出画面? (y/n) ②gl 出画面? (y/n) ③两组 fps ④照片 =="
}

app_step() {
    echo "== [app] Weston 下跑真 App =="
    export XDG_RUNTIME_DIR=$RT
    export QT_QPA_PLATFORM=wayland
    export LD_LIBRARY_PATH="$PWD/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    pgrep -a weston >/dev/null || { echo "!! weston 没在跑, 先执行: sh kiosk/weston_validate.sh probe"; exit 4; }
    lsmod | grep pango_pci >/dev/null || insmod /userdata/mycode/driver/pango_pci_driver.ko
    ls -l /dev/pango_pci_driver || { echo "!! PCIe 驱动节点不存在"; exit 5; }
    if [ ! -x ./adas ]; then
        echo "-- 板端编译 adas (首次需几分钟) --"
        make adas || exit 6
    fi
    if [ ! -x ./adas_gl ]; then
        echo "-- 板端编译 adas_gl --"
        make adas_gl || echo "!! adas_gl 构建失败(不阻塞, 只测 CPU 版)"
    fi

    echo "--- (a) CPU 版 ./adas : 看画面+流畅度, 自动跑 75 秒 ---"
    timeout 75 ./adas --src pcie
    echo "--- PACE 尾行 ---"
    tail -8 /tmp/adas_pace.log 2>/dev/null || echo "(无 PACE 日志)"

    echo ""
    echo "--- (b) GPU 版 ./adas_gl : 有画面=赚到; 黑屏也没关系, 记录即可 ---"
    timeout 75 ./adas_gl --src pcie
    echo "--- PACE 尾行 ---"
    tail -8 /tmp/adas_pace.log 2>/dev/null || echo "(无 PACE 日志)"
    echo ""
    echo "== 请记录: ①adas 画面/流畅度 ②adas_gl 画面 ③两组 PACE 五值 (fps/tick/paint/cap/xfer) =="
}

stop_step() {
    pkill -x weston 2>/dev/null || true
    pkill -x ui_probe 2>/dev/null || true
    systemctl start adas-kiosk 2>/dev/null
    echo "已停 weston, 恢复 adas-kiosk"
}

case "$MODE" in
    install) install_step ;;
    probe)   probe_step ;;
    app)     app_step ;;
    stop)    stop_step ;;
    *) echo "用法: sh kiosk/weston_validate.sh install|probe|app|stop"; exit 1 ;;
esac
