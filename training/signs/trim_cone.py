#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""裁剪 adas14 锥桶训练图 50% (每个来源隔一张删一张), 让限速牌权重提升"""
import os, glob

BASE = "./adas14"
SP = "train"
tags = ["tracon", "b2tsm", "sssvc", "utem_cone", "traffcic"]
removed = 0
for t in tags:
    imgs = sorted(glob.glob(os.path.join(BASE, "images", SP, t + "_*.jpg")))
    for i, p in enumerate(imgs):
        if i % 2 == 0:
            continue
        stem = os.path.splitext(os.path.basename(p))[0]
        lf = os.path.join(BASE, "labels", SP, stem + ".txt")
        os.remove(p)
        if os.path.exists(lf):
            os.remove(lf)
        removed += 1
print("removed cone train images:", removed)
for t in tags:
    n = len(glob.glob(os.path.join(BASE, "images", SP, t + "_*.jpg")))
    print("  %s: %d" % (t, n))
