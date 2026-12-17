#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""1) 扫描 adas14 全部图片找坏图 2) 重建标定集(剔除坏图)"""
import os, glob, random
import cv2

BASE = os.path.dirname(os.path.abspath(__file__))
D14 = BASE + "/adas14"
CALIB = D14 + "/adas14_calib.txt"
random.seed(123)

# ---- 1) 全数据集坏图扫描 ----
bad_all = []
total = 0
for sp in ("train", "val", "test"):
    for p in glob.glob(os.path.join(D14, "images", sp, "*")):
        total += 1
        im = cv2.imread(p)
        if im is None:
            bad_all.append((sp, p))
print("scan: total=%d bad=%d" % (total, len(bad_all)))
for sp, p in bad_all[:20]:
    print("  BAD [%s] %s" % (sp, os.path.basename(p)))

# ---- 2) 删除坏图(+对应标签) ----
for sp, p in bad_all:
    os.remove(p)
    lf = os.path.join(D14, "labels", sp,
                      os.path.splitext(os.path.basename(p))[0] + ".txt")
    if os.path.exists(lf):
        os.remove(lf)
print("removed bad images:", len(bad_all))

# ---- 3) 重建标定集 ----
lines = [l.strip() for l in open(CALIB) if l.strip()]
good, bad = [], []
for p in lines:
    if not os.path.exists(p):
        bad.append(p)
        continue
    if cv2.imread(p) is None:
        bad.append(p)
        continue
    good.append(p)
print("calib: total=%d bad=%d" % (len(lines), len(bad)))

def prefix(name):
    return name.split("_")[0]

if bad:
    for b in bad:
        pre = prefix(os.path.basename(b))
        cands = sorted(glob.glob(D14 + "/images/train/%s_*.jpg" % pre))
        random.shuffle(cands)
        for c in cands:
            if c in good:
                continue
            if cv2.imread(c) is not None:
                good.append(c)
                break
random.shuffle(good)
open(CALIB, "w").write("\n".join(good) + "\n")
print("calib rewritten: %d" % len(good))
