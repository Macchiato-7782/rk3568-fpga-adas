#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""测量预览图中气流线的斜率 (找亮白像素, 拟合)"""
import sys
import numpy as np
import cv2

for name in ["preview_M2_flowA_vertical.png", "preview_M2_flowB_edge.png", "preview_M2_flowC_lane.png"]:
    p = "./ADAS_新功能预览/" + name
    img = cv2.imread(p)
    if img is None:
        print(name, "READ_FAIL"); continue
    h, w = img.shape[:2]
    # 取左侧区域 (x<420) 的亮白像素 (气流线是白色; 车道线是绿色, 灰边是灰色)
    roi = img[:, :420]
    b, g, r = roi[:, :, 0].astype(int), roi[:, :, 1].astype(int), roi[:, :, 2].astype(int)
    mask = (r > 200) & (g > 210) & (b > 220)
    ys, xs = np.where(mask)
    if len(xs) < 30:
        print(name, "no pixels"); continue
    # 按连通域分组, 找最大的几个, 各自拟合斜率
    n, lab = cv2.connectedComponents(mask.astype(np.uint8))
    slopes = []
    for i in range(1, n):
        m = (lab == i)
        if m.sum() < 40:
            continue
        yy, xx = np.where(m)
        # 拟合 dx/dy
        if yy.max() - yy.min() < 20:
            continue
        A = np.polyfit(yy, xx, 1)
        slopes.append(round(float(A[0]), 3))
    print("%-34s streaks=%d slopes=%s" % (name, len(slopes), slopes))
