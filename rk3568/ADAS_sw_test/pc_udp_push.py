#!/usr/bin/env python3
#==============================================================================
# pc_udp_push.py : PC 端往板子推 1280x720 RGB565 视频流 (供 ADAS M2 网流演示)
#------------------------------------------------------------------------------
# 协议(与 frame_source.cpp UdpSource 严格对应):
#   每包 = [0x5A][0x5A][frame_id 高][frame_id 低] + <=1472B 的 RGB565(小端) 负载
#   一帧 1280x720x2 = 1,843,200B -> 1253 包; 收端按帧号变化重启累积, 满一帧出图
#
# 用法:
#   python3 pc_udp_push.py --host 192.168.1.100                 # 内置动态测试图
#   python3 pc_udp_push.py --host 192.168.1.100 --src a.mp4     # 推视频
#   python3 pc_udp_push.py --host 192.168.1.100 --src a.jpg --fps 1 --loop
# 依赖: opencv-python + numpy  (pip install opencv-python numpy)
#==============================================================================
import argparse
import socket
import sys
import time

import numpy as np

W, H = 1280, 720
HDR = b'\x5a\x5a'
PAYLOAD = 1472


def bgr_to_rgb565_le(frame_bgr):
    """BGR uint8 (H,W,3) -> RGB565 little-endian bytes"""
    b = frame_bgr[:, :, 0].astype(np.uint16)
    g = frame_bgr[:, :, 1].astype(np.uint16)
    r = frame_bgr[:, :, 2].astype(np.uint16)
    v = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    return v.astype('<u2').tobytes()


def synth_frame(t):
    """无视频源时的动态测试图: 移动色条 + 时间戳块"""
    import cv2
    f = np.zeros((H, W, 3), np.uint8)
    bar = int((t * 400) % W)
    f[:, :, 0] = 40
    f[:, :, 1] = 40
    f[:, :, 2] = 40
    cv2.rectangle(f, (bar, 100), (bar + 200, H - 100), (0, 200, 255), -1)
    cv2.putText(f, "PC PUSH %dx%d  %.1fs" % (W, H, t), (40, 60),
                cv2.FONT_HERSHEY_SIMPLEX, 1.6, (255, 255, 255), 3)
    cv2.putText(f, "UDP 8080  RGB565", (40, H - 30),
                cv2.FONT_HERSHEY_SIMPLEX, 1.2, (80, 220, 120), 3)
    return f


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--host', required=True, help='板子 IP')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--src', default='', help='视频/图片路径; 留空用内置测试图')
    ap.add_argument('--fps', type=float, default=30.0)
    ap.add_argument('--loop', action='store_true', help='循环播放')
    args = ap.parse_args()

    cap = None
    if args.src:
        import cv2
        cap = cv2.VideoCapture(args.src)
        if not cap.isOpened():
            print('无法打开: %s' % args.src)
            return 1
        is_img = args.src.lower().endswith(('.jpg', '.jpeg', '.png', '.bmp'))
        if is_img:
            ok, img = cap.read()
            if not ok:
                print('读图失败')
                return 1
            cap = None
            still = cv2.resize(img, (W, H))

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 * 1024 * 1024)

    dt = 1.0 / max(args.fps, 0.1) if args.fps > 0 else 0.0
    fid = 0
    t0 = time.time()
    sent = 0
    print('推流 -> %s:%d  %dx%d RGB565  %s' %
          (args.host, args.port, W, H, ('%g fps' % args.fps) if dt else '全速'))

    try:
        while True:
            if cap is not None:
                import cv2
                ok, frame = cap.read()
                if not ok:
                    if args.loop:
                        cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                        continue
                    break
                frame = cv2.resize(frame, (W, H))
            elif args.src:
                frame = still
            else:
                frame = synth_frame(time.time() - t0)

            data = bgr_to_rgb565_le(frame)
            hdr = HDR + bytes([(fid >> 8) & 0xFF, fid & 0xFF])
            for off in range(0, len(data), PAYLOAD):
                pkt = hdr + data[off:off + PAYLOAD]
                sock.sendto(pkt, (args.host, args.port))
            fid = (fid + 1) & 0xFFFF
            sent += 1
            if dt:
                time.sleep(dt)
            if sent % 30 == 0:
                el = time.time() - t0
                print('\r已发 %d 帧  %.1f fps' % (sent, sent / max(el, 1e-3)), end='')
    except KeyboardInterrupt:
        print('\n停止, 共发 %d 帧' % sent)
    return 0


if __name__ == '__main__':
    sys.exit(main())
