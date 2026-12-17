#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""向 voice_service 注入演示事件 (先运行 run.sh, 会听到对应播报)"""
import json
import socket
import time

SOCK = "/tmp/veh_voice.sock"
EVENTS = [
    {"alarm": 0, "state": 1, "speed": 20, "limit": 0, "tl": 2, "lane": 2},
    {"alarm": 0, "state": 1, "speed": 25, "limit": 40, "tl": 2, "lane": 2},
    {"alarm": 0, "state": 1, "speed": 28, "limit": 40, "tl": 1, "lane": 2},
    {"alarm": 3, "state": 9, "speed": 20, "limit": 40, "tl": 1, "lane": 2, "zone": 1},
    {"alarm": 4, "state": 10, "speed": 18, "limit": 40, "tl": 1, "lane": 2, "zone": 0},
    {"alarm": 6, "state": 1, "speed": 55, "limit": 40, "tl": 1, "lane": 2},
    {"alarm": 5, "state": 8, "speed": 40, "limit": 40, "tl": 1, "lane": 2, "side": 1},
    {"alarm": 0, "state": 1, "speed": 40, "limit": 40, "tl": 1, "lane": 2},
]

s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
sent = 0
for e in EVENTS:
    data = (json.dumps(e) + "\n").encode()
    for attempt in range(10):
        try:
            s.sendto(data, SOCK)
            sent += 1
            break
        except (FileNotFoundError, ConnectionRefusedError) as ex:
            if attempt == 9:
                print(f"send failed after retries: {ex} (服务是否已启动?)")
            time.sleep(0.5)
    time.sleep(1.2)
print(f"done, sent={sent}/{len(EVENTS)}")
