#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
slideshow.py : 1.9" ST7789 循环播放 (静态 3s/张 + 赛博故障转场)
用法: python3 slideshow.py [A|B]     # A=剧烈版  B=克制版
"""
import json
import signal
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import st7789  # noqa: E402


def main():
    ver = "A"
    for a in sys.argv[1:]:
        if a.upper() in ("A", "B"):
            ver = a.upper()
    st7789._apply_cli(sys.argv[1:])      # 支持 --rot/--xoff/--yoff/--noinv/--hz 现场调
    man_path = HERE / f"frames_{ver}" / "manifest.json"
    man = json.loads(man_path.read_text(encoding="utf-8"))
    dev = st7789.St7789()
    # 冷启动预热: 复刻 "probe_dc 先刷一屏再播放" 的成功路径 (多次初始化)
    for attempt in range(3):
        dev.init()
        dev.fill(0, 0, 0)
        time.sleep(0.35)
    dev.init()
    stop = {"flag": False}
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__("flag", True))
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__("flag", True))
    cache = {}

    def frame(name: str) -> bytes:
        if name not in cache:
            cache[name] = (HERE / f"frames_{ver}" / name).read_bytes()
        return cache[name]

    print(f"[display] slideshow {ver} 启动", flush=True)
    while not stop["flag"]:
        for seg in man:
            if stop["flag"]:
                break
            if "frame" in seg:
                raw = frame(seg["frame"])
                dev.show(raw)
                dev.show(raw)            # 二次写入: 消除底行残留/花屏
                t_end = time.time() + seg.get("hold_ms", 3000) / 1000.0
                while not stop["flag"] and time.time() < t_end:
                    time.sleep(0.1)
            else:
                dt = 1.0 / seg.get("fps", 22)
                for n in seg["frames"]:
                    if stop["flag"]:
                        break
                    dev.show(frame(n))
                    time.sleep(dt)
    dev.close()
    print("[display] 已退出", flush=True)


if __name__ == "__main__":
    main()
