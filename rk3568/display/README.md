# 1.9" ST7789 循环播放 (320×170 横屏 · 3s/张 · 赛博故障转场)

## 一、接线（按板子 40P 原理图 J5，注意：**不是树莓派信号定义**）

| ST7789 屏 | 板子 40P 针 | 信号（原理图网名） | 说明 |
|---|---|---|---|
| VCC | **1** | VDD_3V3_MAIN | 3.3V（万用表确认过 pin1 对 GND=3.3V） |
| GND | **6** | GND | |
| SCL | **21** | SPI2_CLK | |
| SDA | **17** | SPI2_MOSI | 只写，MISO 不接 |
| CS | **24** | SPI2_CS0 | |
| DC | **7 或 11** | GPIO1 / GPIO2 | 编号待映射后写入 st7789.py |
| RES | **11 或 15** | GPIO2 / GPIO4 | 同上 |
| BLC | **1 或 37** | VDD_3V3_MAIN | 背光常亮（37 号也标 3V3，可用万用表确认） |

⚠️ 重点：40P 的 SPI 是 **SPI2**（pin17/19/21/24/26），而板子当前只暴露了
`/dev/spidev0.0`、`/dev/spidev4.0` —— **SPI2 可能未在设备树启用**。
上线前需确认（见"四、依赖检查"）。

## 二、安装（板上）

```bash
# 整目录拷到 /userdata/display
chmod +x /userdata/display/*.sh

# 开机自启（两个服务：先抢绑 SPI2，再播放）
cp /userdata/display/spidev2.service /userdata/display/display.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable spidev2.service display.service
systemctl start spidev2.service display.service

# 状态 / 日志
systemctl status display.service --no-pager
tail -f /tmp/display.log
```
无屏/SPI 未就绪时脚本会静默退出（不影响 ADAS 与语音）。

## 三、调参（第一次点亮必做）

```bash
cd /userdata/display
python3 st7789.py --test
```
依次显示：红/绿/蓝/白/黑/彩条/网格。根据现象调 `st7789.py` 顶部常量：

| 现象 | 调整 |
|---|---|
| 图像左/右偏移、边缘花边 | `X_OFF`（170 宽面板常见 35） |
| 上下偏移 | `Y_OFF` |
| 方向不对 | `ROT`（0/1/2/3 = 0°/90°/180°/270°） |
| 颜色反了（黑白互换） | `INVERT` = False |
| 颜色错乱（红蓝互换等） | 调 `MADCTL`（0x60 ↔ 0xA0） |
| 花屏/撕裂 | 降 `SPI_HZ`（40M→24M→12M） |

## 四、依赖检查（SPI2 是否可用）

```bash
for d in /proc/device-tree/spi*; do echo "== $d"; cat $d/status 2>/dev/null; echo; done
cat /sys/kernel/debug/pinctrl/*/pinmux-pins | grep -i spi
ls /boot; cat /boot/extlinux/extlinux.conf 2>/dev/null
```

- 若存在 `spi2` 节点且 status=okay 但无 `/dev/spidev2.X` → 需要加 spidev 子节点（DT 覆盖）
- 若 `spi2` 节点不存在/disabled → 需要设备树启用（或退化为 GPIO 软 SPI，仅静态轮播可用）

## 五、版本切换（故障转场风格）

```bash
bash slideshow.sh A   # 剧烈版（大面积错位+雪花+反色闪）
bash slideshow.sh B   # 克制版（细扫描线+小块错位）
```
改默认版本：`/etc/systemd/system/display.service` 里 `slideshow.sh A` → `B`，然后 `systemctl daemon-reload && systemctl restart display`。

## 六、文件说明

```
display/
  st7789.py       驱动（纯标准库：SPI ioctl + sysfs GPIO），--test 调参
  slideshow.py    播放器（读 manifest 循环）
  slideshow.sh    启动脚本（无 spidev 静默退出）
  display.service systemd 开机自启
  frames_A/       剧烈版帧 (45 个 raw + manifest.json)
  frames_B/       克制版帧 (33 个 raw + manifest.json)
```

PC 端生成器：`voice_pkg/display/make_frames.py`（换图/换风格后重跑即可），
预览 GIF：`voice_pkg/display/preview_A.gif` / `preview_B.gif`。
