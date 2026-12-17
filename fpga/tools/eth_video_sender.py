#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#==============================================================================
# eth_video_sender : PC -> FPGA(YT8521 PHY2) 千兆 UDP 视频推流器
#------------------------------------------------------------------------------
# 帧格式: 每帧 = 1280x720 RGB565(小端) = 1,843,200 字节
#   每 UDP 包 = [5A][5A][frame_id 高][frame_id 低] + 最多 1472 字节画面数据
#   每帧拆 1253 个包, 默认 30fps 节流
# 用法:
#   python eth_video_sender.py                       # 彩条自检模式(测链路)
#   python eth_video_sender.py --video xxx.mp4       # 推视频文件(循环)
#   python eth_video_sender.py --screen 1            # 实时推电脑屏幕(1=主屏)
#   python eth_video_sender.py --fps 25 --ip 192.168.0.2 --port 8080
# 前置: PC 网卡静态 IP 192.168.0.3/24, 网线直连板子 FPGA 侧 RJ45
# 依赖: pip install -i https://mirrors.aliyun.com/pypi/simple/ numpy opencv-python mss
#==============================================================================
import socket
import time
import argparse

import numpy as np
import cv2

try:
    import mss as mss_lib
    HAS_MSS = True
except ImportError:
    HAS_MSS = False

W, H = 1280, 720
PAYLOAD = 1472          # UDP 载荷上限(4B 帧头 + 1472B 数据 <= 1500 MTU)
DEFAULT_IP = "192.168.0.2"
DEFAULT_PORT = 8080


def bgr_to_rgb565(frame):
    """BGR 图像 -> RGB565 小端字节串"""
    b = frame[:, :, 0].astype(np.uint16)
    g = frame[:, :, 1].astype(np.uint16)
    r = frame[:, :, 2].astype(np.uint16)
    rgb565 = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    return rgb565.astype("<u2").tobytes()


def test_pattern():
    """8 竖条彩条测试图"""
    img = np.zeros((H, W, 3), np.uint8)
    colors = [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0),
              (255, 0, 255), (0, 255, 255), (255, 255, 255), (0, 0, 0)]
    for i, c in enumerate(colors):
        img[:, i * W // 8:(i + 1) * W // 8] = c
    return img


def send_frame(sock, dest, payload, fid):
    """一帧拆 1253 个 UDP 包发出"""
    header = bytes([0x5A, 0x5A, (fid >> 8) & 0xFF, fid & 0xFF])
    n = len(payload)
    off = 0
    while off < n:
        chunk = payload[off:off + PAYLOAD]
        off += len(chunk)
        sock.sendto(header + chunk, dest)


def main():
    ap = argparse.ArgumentParser(description="FPGA 以太网视频推流器")
    ap.add_argument("--video", default=None, help="视频文件路径, 缺省=彩条自检")
    ap.add_argument("--screen", type=int, default=None,
                    help="实时推电脑屏幕(1=主屏, 2/3=其他屏), 与 --video 互斥")
    ap.add_argument("--fps", type=int, default=30, help="推流帧率(默认30)")
    ap.add_argument("--loop", type=int, default=0, help="视频循环次数, 0=无限(默认)")
    ap.add_argument("--ip", default=DEFAULT_IP, help="FPGA IP(默认 192.168.0.2)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help="FPGA UDP 端口(默认 8080)")
    ap.add_argument("--bind", default="192.168.0.3",
                    help="本机网卡源 IP, 强制走该网卡发(默认 192.168.0.3)")
    args = ap.parse_args()

    if args.screen is not None and not HAS_MSS:
        print("缺少 mss 库: pip install -i https://mirrors.aliyun.com/pypi/simple/ mss")
        return

    dest = (args.ip, args.port)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind((args.bind, 0))
    except OSError as e:
        print("绑定网卡失败(%s: %s), 请检查本机网卡 IP 是否为 %s" % (args.bind, e, args.bind))
        return
    period = 1.0 / args.fps

    sct = None
    monitor = None
    if args.screen is not None:
        sct = mss_lib.mss()
        if args.screen >= len(sct.monitors):
            print("屏幕编号 %d 不存在(共 %d 个), 改用主屏" % (args.screen, len(sct.monitors) - 1))
            args.screen = 1
        monitor = sct.monitors[args.screen]

    fid = 0
    loops = 0
    fps_cnt = 0
    fps_t0 = time.time()
    print("== 以太网视频推流器 ==")
    print("  目标: %s:%d | %dfps | 画面 %dx%d RGB565" % (args.ip, args.port, args.fps, W, H))
    print("  模式: %s" % ("屏幕推流(屏%d)" % args.screen if args.screen else ("视频:" + args.video if args.video else "彩条自检")))
    print("  帧格式: [5A][5A][帧号高][帧号低] + 数据, 每帧 1253 包")

    try:
        while True:
            if args.screen is not None:
                shot = sct.grab(monitor)               # BGRA
                frame = np.asarray(shot)[:, :, :3]     # 去掉 alpha -> BGR
                frame = cv2.resize(frame, (W, H))
            elif args.video:
                cap = cv2.VideoCapture(args.video)
                if not cap.isOpened():
                    print("无法打开视频:", args.video)
                    return
                while True:
                    ok, frame = cap.read()
                    if not ok:
                        break
                    frame = cv2.resize(frame, (W, H))
                    payload = bgr_to_rgb565(frame)
                    t0 = time.time()
                    send_frame(sock, dest, payload, fid)
                    fid = (fid + 1) & 0xFFFF
                    fps_cnt += 1
                    dt = time.time() - t0
                    if dt < period:
                        time.sleep(period - dt)
                    if time.time() - fps_t0 >= 5.0:
                        print("  推流中... 帧号=%d 实际帧率=%.1f" % (fid, fps_cnt / (time.time() - fps_t0)))
                        fps_cnt = 0
                        fps_t0 = time.time()
                cap.release()
                loops += 1
                if args.loop and loops >= args.loop:
                    break
            else:
                frame = test_pattern()

            payload = bgr_to_rgb565(frame)
            t0 = time.time()
            send_frame(sock, dest, payload, fid)
            fid = (fid + 1) & 0xFFFF
            fps_cnt += 1
            dt = time.time() - t0
            if dt < period:
                time.sleep(period - dt)
            if time.time() - fps_t0 >= 5.0:
                mode = "屏幕" if args.screen else "彩条"
                print("  %s推流中... 帧号=%d 实际帧率=%.1f" % (mode, fid, fps_cnt / (time.time() - fps_t0)))
                fps_cnt = 0
                fps_t0 = time.time()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        sock.close()


if __name__ == "__main__":
    main()

