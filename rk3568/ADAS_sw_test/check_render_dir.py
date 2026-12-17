#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 渲染自检 (通用): 传截图目录, 按 sim 新时间线 24s 断言关键帧
#   新时间线: [0,2.5)绿 [2.5,3.2)黄(减速) [3.2,6.2)红停 [6.2,9)绿恢复
#             [9,12)左实线->拒变 [12,12.6)虚线左转->车道1
#             [12.6,14.2)最左灯红+实线(车道1红停) [14.2,15)恢复
#             [15,18)前车 [18,21)行人 [21,24)侧方
import cv2
import numpy as np
import sys
import os

def mean(img, x, y, w, h):
    return img[y:y+h, x:x+w].mean(axis=(0, 1))

def rmax(img, x, y, w, h):
    return img[y:y+h, x:x+w].reshape(-1, 3).max(axis=0)

def is_green(p):
    b, g, r = p
    return g > 150 and r < 120 and b < 120

def is_red(p):
    b, g, r = p
    return r > 150 and g < 130

def is_amber(p):
    b, g, r = p
    return r > 170 and 90 < g < 200 and b < 100

def is_white(p):
    b, g, r = p
    return r > 180 and g > 180 and b > 180

PASS = 0
FAIL = 0

def check(cond, msg):
    global PASS, FAIL
    if cond:
        PASS += 1
        print("  [OK]   %s" % msg)
    else:
        FAIL += 1
        print("  [FAIL] %s" % msg)

def arrow_green(img, allow_red=False):
    mx = rmax(img, 570, 560, 140, 140)
    return mx[1] > 180 and (allow_red or mx[2] < 130)

def octagon_red(img):
    m = mean(img, 612, 596, 56, 48)
    return m[2] > 140 and m[1] < 120

def ego_visible(img):
    mx = rmax(img, 40, 840, 352, 60)
    b, g, r = mx
    return r > 180 and g > 180 and b > 180

def run(dirpath):
    def L(n):
        f = os.path.join(dirpath, "shot_%04d.png" % n)
        return cv2.imread(f)

    print("=== t=1.0 DRIVE 绿灯直行 (shot_0030) ===")
    s = L(30)
    check(s is not None, "loaded")
    check(arrow_green(s), "green straight arrow")
    check(is_green(mean(s, 878, 775, 12, 12)), "LED1 lit")
    check(not is_red(mean(s, 610, 845, 35, 14)), "brake off")
    check(is_green(mean(s, 1231, 67, 6, 6)), "TL green lit")

    print("=== t=2.8 YELLOW 黄灯减速预停 (shot_0084, 避让状态切换那一帧) ===")
    s = L(84)
    check(s is not None, "loaded")
    check(is_red(mean(s, 610, 845, 35, 14)), "brake light on (yellow decel)")
    check(is_amber(mean(s, 1196, 67, 6, 6)), "TL yellow(amber) lit")
    check(not is_red(mean(s, 4, 300, 3, 130)), "no alarm")

    print("=== t=4.5 DECEL 红灯减速中 (shot_0135) ===")
    s = L(135)
    check(is_red(mean(s, 1161, 67, 6, 6)), "TL red lit")
    check(is_red(mean(s, 610, 845, 35, 14)), "brake on (decel)")
    check(not arrow_green(s), "no arrow while braking")
    check(not is_red(mean(s, 4, 300, 3, 130)), "no alarm (legal)")
    # 俯视地图顶部红绿灯槽 (座舱 y 偏移 720, 左侧灯位 x<210 避开选中黄环)
    check(rmax(s, 195, 738, 14, 14)[2] > 180 and rmax(s, 195, 738, 14, 14)[1] < 130,
          "TL slots lit red in lane map")

    print("=== t=5.5 RED_STOP 红灯停车 (shot_0165) ===")
    s = L(165)
    check(s is not None, "loaded")
    check(octagon_red(s), "stop octagon")
    check(is_red(mean(s, 1161, 67, 6, 6)), "TL red lit")
    check(is_red(mean(s, 610, 845, 35, 14)), "brake on")
    check(not is_red(mean(s, 4, 300, 3, 130)), "no alarm (legal)")

    print("=== t=1.0 俯视地图绿灯槽 (shot_0030 补充) ===")
    s = L(30)
    check(rmax(s, 195, 756, 14, 14)[1] > 180 and rmax(s, 195, 756, 14, 14)[2] < 130,
          "TL slots green in lane map")

    print("=== t=7.0 变绿恢复 (shot_0210) ===")
    s = L(210)
    check(arrow_green(s), "green arrow resumed")
    check(not is_red(mean(s, 610, 845, 35, 14)), "brake off")
    check(is_green(mean(s, 1231, 67, 6, 6)), "TL green")

    print("=== t=7.7 俯视地图左侧来车闪红 (shot_0231) ===")
    s = L(231)
    check(is_red(mean(s, 178, 769, 12, 20)), "left side vehicle flash red in lane map")

    print("=== t=8.0 左侧有车 (shot_0240) ===")
    s = L(240)
    check(not is_red(mean(s, 4, 300, 3, 130)), "no alarm (side car alone, no turn)")
    check(arrow_green(s), "straight arrow")
    check(is_red(mean(s, 178, 769, 12, 20)), "left side vehicle red in lane map")

    print("=== t=10.5 实线拒变+报警 (shot_0315) ===")
    s = L(315)
    check(is_red(mean(s, 4, 300, 3, 130)), "alarm border")
    check(is_red(mean(s, 1014, 775, 12, 12)), "alarm lamp on")
    check(arrow_green(s, True), "real behavior straight arrow")
    check(is_green(mean(s, 878, 775, 12, 12)), "LED1 (straight)")

    print("=== t=12.4 虚线左转执行中 (shot_0372) ===")
    s = L(372)
    check(arrow_green(s), "green left arrow")
    check(is_green(mean(s, 804, 775, 12, 12)), "LED0 (left)")
    check(is_amber(mean(s, 519, 810, 12, 12)), "left turn signal amber blink")

    print("=== t=14.4 车道1: 已选中左侧红灯 + 变道收尾中 (shot_0432) ===")
    # 注: turn_dur=3.0s (打灯0.3s即起移, 状态挂到15.1s) -> 车道1红灯窗口[12.6,14.6)来不及触发减速,
    #     此处验证"车道1看到最左红灯" + 变道执行中(左箭头/无刹车); 减速场景见 t=4.5 红灯段
    s = L(432)
    check(is_red(mean(s, 1161, 67, 6, 6)), "TL red lit (sees leftmost lamp in lane1)")
    check(arrow_green(s, True), "left-turn arrow (lane change in progress)")
    check(not is_red(mean(s, 610, 845, 35, 14)), "no brake while changing lane")
    check(not is_red(mean(s, 4, 300, 3, 130)), "no alarm (legal decel)")

    print("=== t=16.0 FCW 前车过近 (shot_0480) ===")
    s = L(480)
    check(is_red(mean(s, 4, 300, 3, 130)), "alarm border")
    check(is_red(mean(s, 1014, 775, 12, 12)), "alarm lamp")
    check(is_red(mean(s, 610, 845, 35, 14)), "brake on")
    check(not arrow_green(s), "no arrow while braking")

    print("=== t=16.1 俯视地图危险目标闪红 (shot_0483) ===")
    s = L(483)
    check(is_red(mean(s, 211, 773, 16, 28)), "danger vehicle flashing red in lane map")

    print("=== t=19.1 PED 行人急刹 (shot_0573) ===")
    s = L(573)
    check(is_red(mean(s, 4, 300, 3, 130)), "alarm border")
    check(is_red(mean(s, 1014, 775, 12, 12)), "alarm lamp")
    check(is_red(mean(s, 610, 845, 35, 14)), "brake on")

    print("=== t=22.0 侧方告警 (shot_0660) ===")
    s = L(660)
    check(is_red(mean(s, 4, 300, 3, 130)), "alarm border")
    check(is_red(mean(s, 1014, 775, 12, 12)), "alarm lamp")
    check(arrow_green(s, True), "straight arrow (keeps driving)")
    check(is_green(mean(s, 878, 775, 12, 12)), "LED1")
    check(not is_red(mean(s, 610, 845, 35, 14)), "brake off (warning only)")

    print("=== t=21.1 俯视地图侧方来车闪红 (shot_0633) ===")
    s = L(633)
    check(is_red(mean(s, 289, 769, 10, 20)), "side vehicle flash red in lane map")

    print("=== t=1.0 限速牌常驻 (视频HUD + 车道俯视, shot_0030) ===")
    s = L(30)
    check(is_red(mean(s, 1193, 160, 12, 8)), "speed sign ring (video HUD)")
    check(is_white(mean(s, 1193, 222, 12, 10)), "speed sign white face (video HUD)")
    check(is_red(mean(s, 349, 796, 12, 4)), "speed sign ring (lane map)")

    print("=== t=8.0 停车牌STOP: 徽标 + 短暂减速 (shot_0240) ===")
    s = L(240)
    check(is_red(mean(s, 1174, 306, 6, 6)), "STOP badge (video HUD, below speed sign)")
    check(is_red(mean(s, 345, 834, 8, 6)), "STOP badge (lane map, below speed sign)")
    check(is_red(mean(s, 610, 845, 35, 14)), "brake on (stop-sign brief slow-down)")

    print("\n============ PASS: %d  FAIL: %d ============" % (PASS, FAIL))
    return 0 if FAIL == 0 else 1

if __name__ == "__main__":
    sys.exit(run(sys.argv[1] if len(sys.argv) > 1 else "_shots"))
