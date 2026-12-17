#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
st7789.py : 1.9" ST7789 (170x320) SPI 屏驱动 —— 纯标准库, 零依赖
  SPI : fcntl.ioctl 直驱 /dev/spidevX.Y (不用 spidev 包)
  GPIO: sysfs (/sys/class/gpio) 控制 DC / RES

用法:
  python3 st7789.py --test        # 全屏色块/网格/彩条 (调 X_OFF/Y_OFF/ROT/INVERT)
  python3 st7789.py --gpio-test N # 翻转 GPIO N 两秒 (验证接线用)
"""
import struct
import sys
import time
from pathlib import Path

try:
    import fcntl
except ImportError:      # Windows/PC 上仅用于查看参数, 无 SPI
    fcntl = None

# ======================= 接线配置 (已按实测填好) =======================
SPI_DEV = "/dev/spidev2.0"     # 40P 的 SPI2 (已从 CAN mcp2515 抢绑)
SPI_HZ = 40000000              # 40MHz (ST7789 写上限 62.5MHz)
GPIO_DC = 91                   # pin7 = GPIO2_D3 (实测可出画面)
GPIO_RST = 90                  # pin11 = RESET (实测: 先复位再初始化才成功)
W, H = 320, 170                # 横屏
ROT = 3                        # 0=0° 1=90° 2=180° 3=270° (实测 1 是倒的, 3 为正)
X_OFF, Y_OFF = 0, 35           # 170宽面板: 横屏时 Y 偏移 35 (官方资料)
INVERT = True                  # 官方初始化含 0x21 (INVON)
# =======================================================================

# ----------------------- sysfs GPIO -----------------------
class GpioOut:
    def __init__(self, num: int):
        self.num = int(num)
        self.p = Path(f"/sys/class/gpio/gpio{self.num}")
        if not self.p.exists():
            Path("/sys/class/gpio/export").write_text(str(self.num))
            time.sleep(0.15)
        (self.p / "direction").write_text("out")
        self.val = self.p / "value"

    def set(self, v: int):
        self.val.write_text("1" if v else "0")


# ----------------------- SPI (ioctl) -----------------------
_SPI_IOC_WR_MODE = 0x40016B01
_SPI_IOC_WR_BITS_PER_WORD = 0x40016B03
_SPI_IOC_WR_MAX_SPEED_HZ = 0x40046B04
# struct spi_ioc_transfer: tx u64, rx u64, len u32, speed u32, delay u16,
#                          bits u8, cs_change u8, tx_nbits u8, rx_nbits u8, pad u16
_SPI_IOC_MSG1 = 0x40000000 | (32 << 16) | (0x6B << 8) | 0


class SpiDev:
    def __init__(self, dev: str, hz: int):
        if fcntl is None:
            raise RuntimeError("fcntl 不可用 (本脚本需在 Linux 板端运行)")
        self.hz = hz
        self.fd = open(dev, "r+b", buffering=0)
        fcntl.ioctl(self.fd, _SPI_IOC_WR_MODE, struct.pack("B", 0))          # MODE0
        fcntl.ioctl(self.fd, _SPI_IOC_WR_BITS_PER_WORD, struct.pack("B", 8))
        fcntl.ioctl(self.fd, _SPI_IOC_WR_MAX_SPEED_HZ, struct.pack("I", hz))

    def write(self, data: bytes):
        if not data:
            return
        import ctypes
        buf = ctypes.create_string_buffer(bytes(data), len(data))
        xfer = struct.pack("QQIIHBBBBH", ctypes.addressof(buf), 0,
                           len(data), self.hz, 0, 8, 0, 0, 0, 0)
        fcntl.ioctl(self.fd, _SPI_IOC_MSG1, xfer)


def ensure_spidev(dev: str):
    """spidev2.0 不在时自动抢绑 (CAN mcp2515 -> spidev)"""
    if Path(dev).exists():
        return
    script = Path(__file__).resolve().parent / "bind_spidev2.sh"
    if script.exists():
        import subprocess
        subprocess.call(["bash", str(script)])


# ----------------------- ST7789 -----------------------
class St7789:
    def __init__(self):
        ensure_spidev(SPI_DEV)
        self.spi = SpiDev(SPI_DEV, SPI_HZ)
        self.dc = GpioOut(GPIO_DC) if GPIO_DC > 0 else None
        self.rst = GpioOut(GPIO_RST) if GPIO_RST > 0 else None

    def _dc(self, v: int):
        if self.dc:
            self.dc.set(v)

    def cmd(self, c: int, data: bytes = b""):
        self._dc(0)
        self.spi.write(bytes([c]))
        if data:
            self._dc(1)
            self.spi.write(data)

    def data(self, d: bytes):
        self._dc(1)
        self.spi.write(d)

    def init(self):
        """实测可出画面的初始化序列 (旧参数版) + 官方硬件复位脉冲"""
        if self.rst:
            # 官方: RST 低 20ms -> 高 -> 100ms
            self.rst.set(0)
            time.sleep(0.02)
            self.rst.set(1)
            time.sleep(0.12)
        self.cmd(0x01)                     # SWRESET
        time.sleep(0.12)
        self.cmd(0x11)                     # SLPOUT
        time.sleep(0.12)
        self.cmd(0x3A, b"\x55")            # COLMOD 16bit
        madt = {0: 0x00, 1: 0x60, 2: 0xC0, 3: 0xA0}.get(ROT, 0x60)
        self.cmd(0x36, bytes([madt]))      # MADCTL
        self.cmd(0xB2, b"\x0C\x0C\x00\x33\x33")
        self.cmd(0xB7, b"\x35")
        self.cmd(0xBB, b"\x19")
        self.cmd(0xC0, b"\x2C")
        self.cmd(0xC2, b"\x01")
        self.cmd(0xC3, b"\x12")
        self.cmd(0xC4, b"\x20")
        self.cmd(0xC6, b"\x0F")
        self.cmd(0xD0, b"\xA4\xA1")
        self.cmd(0xE0, b"\xD0\x04\x0D\x11\x13\x2B\x3F\x54\x4C\x18\x0D\x0B\x1F\x23")
        self.cmd(0xE1, b"\xD0\x04\x0C\x11\x13\x2C\x3F\x44\x51\x2F\x1F\x1F\x20\x23")
        self.cmd(0x21 if INVERT else 0x20)  # INVON / INVOFF
        self.cmd(0x29)                     # DISPON
        time.sleep(0.05)

    def window(self, x0, y0, x1, y1):
        x0 += X_OFF
        x1 += X_OFF
        y0 += Y_OFF
        y1 += Y_OFF
        self.cmd(0x2A, struct.pack(">HH", x0, x1))
        self.cmd(0x2B, struct.pack(">HH", y0, y1))
        self.cmd(0x2C)

    def show(self, raw: bytes):
        """raw: W*H*2 字节, 大端 RGB565 (高字节先发)"""
        self.window(0, 0, W - 1, H - 1)
        step = 32768
        for i in range(0, len(raw), step):
            self.data(raw[i:i + step])

    def fill(self, r, g, b):
        v = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
        px = struct.pack(">H", v) * (W * H)
        self.show(px)

    def close(self):
        try:
            self.spi.fd.close()
        except Exception:
            pass


def test_pattern():
    print(f"[st7789] spi={SPI_DEV} dc={GPIO_DC} rst={GPIO_RST} "
          f"rot={ROT} xoff={X_OFF} yoff={Y_OFF} inv={INVERT} hz={SPI_HZ}")
    dev = St7789()
    dev.init()
    try:
        print("红/绿/蓝/白/黑/彩条/网格...")
        for col in ((255, 0, 0), (0, 255, 0), (0, 0, 255),
                    (255, 255, 255), (0, 0, 0)):
            dev.fill(*col)
            time.sleep(0.6)
        # 彩条: 8 条
        bars = []
        for y in range(H):
            row = b""
            for i in range(8):
                c = (i * 32, 255 - i * 32, (i * 64) % 256)
                v = ((c[0] >> 3) << 11) | ((c[1] >> 2) << 5) | (c[2] >> 3)
                row += struct.pack(">H", v) * (W // 8)
            bars.append(row)
        dev.show(b"".join(bars))
        time.sleep(1.0)
        # 网格 (检查偏移/边角)
        grid = []
        for y in range(H):
            row = b""
            for x in range(W):
                on = (x % 32 == 0) or (y % 32 == 0) or x == W - 1 or y == H - 1
                v = 0xFFFF if on else 0x0000
                row += struct.pack(">H", v)
            grid.append(row)
        dev.show(b"".join(grid))
        print("完成. 若图像偏移/花屏, 调 X_OFF/Y_OFF/ROT/INVERT 后重跑 --test")
        time.sleep(3.0)
    finally:
        dev.close()


def _apply_cli(argv):
    """命令行覆盖配置(现场调试不用改文件):
    --spi /dev/spidevX.Y  --dc N  --rst N  --rot 0..3  --xoff N  --yoff N  --portrait
    """
    global SPI_DEV, GPIO_DC, GPIO_RST, ROT, X_OFF, Y_OFF, INVERT, W, H, SPI_HZ
    it = iter(range(len(argv)))
    i = 0
    while i < len(argv):
        a = argv[i]
        if a in ("--spi", "--dc", "--rst", "--rot", "--xoff", "--yoff", "--hz") and i + 1 < len(argv):
            v = argv[i + 1]
            if a == "--spi":
                SPI_DEV = v
            elif a == "--dc":
                GPIO_DC = int(v)
            elif a == "--rst":
                GPIO_RST = int(v)
            elif a == "--rot":
                ROT = int(v)
            elif a == "--xoff":
                X_OFF = int(v)
            elif a == "--yoff":
                Y_OFF = int(v)
            elif a == "--hz":
                SPI_HZ = int(v)
            i += 2
        elif a == "--portrait":
            W, H, ROT, X_OFF, Y_OFF = 170, 320, 0, 35, 0   # 官方竖屏: X 偏移 35
            i += 1
        elif a == "--noinv":
            INVERT = False
            i += 1
        else:
            i += 1


def gpio_test(num: int):
    p = GpioOut(num)
    for _ in range(4):
        p.set(1)
        time.sleep(0.25)
        p.set(0)
        time.sleep(0.25)
    print(f"GPIO {num} 翻转 4 次完成")


if __name__ == "__main__":
    _apply_cli(sys.argv[1:])
    if "--test" in sys.argv:
        test_pattern()
    elif "--gpio-test" in sys.argv:
        k = sys.argv.index("--gpio-test")
        gpio_test(int(sys.argv[k + 1]))
    else:
        print(__doc__)
        print(f"当前: spi={SPI_DEV} dc={GPIO_DC} rst={GPIO_RST} rot={ROT} "
              f"xoff={X_OFF} yoff={Y_OFF} inv={INVERT}")
