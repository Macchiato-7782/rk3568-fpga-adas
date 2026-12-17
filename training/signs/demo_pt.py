#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""用 .pt 模型生成效果对比图 (原图 | 检测), 放到 demo_pt_out/"""
import glob, os, random
import cv2
import numpy as np
os.environ.setdefault("YOLO_CONFIG_DIR", os.path.abspath(".yolo-config"))
from ultralytics import YOLO

BASE = os.path.dirname(os.path.abspath(__file__))
MODEL = BASE + "/../runs/adas14/weights/best.pt"
OUT = BASE + "/demo_pt_out"
os.makedirs(OUT, exist_ok=True)
random.seed(5)

pool = []
for t, n in [("sign", 6), ("tracon", 2), ("b2tsm", 3), ("traffcic", 4),
             ("water", 5), ("zebra", 6)]:
    fs = sorted(glob.glob(BASE + "/adas14/images/test/%s_*.jpg" % t))
    pool += random.sample(fs, min(n, len(fs)))
print("pool:", len(pool), flush=True)

model = YOLO(MODEL)
results = model.predict(pool, imgsz=640, conf=0.30, verbose=False, device=0)

for i, r in enumerate(results):
    src = cv2.imread(r.path)
    vis = r.plot()
    h = 640
    left = cv2.resize(src, (int(src.shape[1] * h / src.shape[0]), h))
    right = cv2.resize(vis, (int(vis.shape[1] * h / vis.shape[0]), h))
    canvas = np.hstack([left, right])
    name = "%02d_%s" % (i + 1, os.path.basename(r.path))
    cv2.imwrite(os.path.join(OUT, name), canvas)
    names = []
    if r.boxes is not None and len(r.boxes):
        cls = r.boxes.cls.cpu().numpy().astype(int)
        conf = r.boxes.conf.cpu().numpy()
        names = ["%s:%.2f" % (r.names[c], s) for c, s in zip(cls, conf)][:4]
    print("%s  dets=%d %s" % (name, 0 if r.boxes is None else len(r.boxes), " ".join(names)), flush=True)
print("DEMO_PT_DONE")
