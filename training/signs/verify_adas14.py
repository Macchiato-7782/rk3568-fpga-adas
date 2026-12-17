#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""校验 adas14 数据集"""
import glob, os
from collections import Counter

OUT = "./adas14"
NAMES = ["pl20", "pl30", "pl40", "pl50", "pl60", "pl70", "pl80", "pl90", "pl100",
         "pl110", "pl120", "cone", "water_barrier", "zebra"]

for sp in ("train", "val", "test"):
    c = Counter()
    bad = 0
    for lf in glob.glob(os.path.join(OUT, "labels", sp, "*.txt")):
        for ln in open(lf):
            t = ln.split()
            if not t:
                continue
            try:
                ci = int(float(t[0]))
            except ValueError:
                bad += 1
                continue
            if ci < 0 or ci >= 14:
                bad += 1
                continue
            c[ci] += 1
    nimg = len(glob.glob(os.path.join(OUT, "images", sp, "*")))
    print("%s: images=%d boxes=%d bad=%d" % (sp, nimg, sum(c.values()), bad))
    for i in range(14):
        print("   %2d %-14s %d" % (i, NAMES[i], c.get(i, 0)))
