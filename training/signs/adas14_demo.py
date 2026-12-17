#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ADAS 14类模型 效果展示: 批量推理 -> 每类挑最好的 -> 原图+检测并排图
用法: python3 adas14_demo.py <onnx> <calib.txt> <out_dir>
"""
import os, sys, glob, random
import numpy as np
import cv2

ONNX = sys.argv[1]
CALIB = sys.argv[2]
OUT = sys.argv[3]
IMG_SIZE = 640
OBJ_THRESH = 0.35
NMS_THRESH = 0.45
random.seed(3)

NAMES = ["pl20", "pl30", "pl40", "pl50", "pl60", "pl70", "pl80", "pl90", "pl100",
         "pl110", "pl120", "cone", "water_barrier", "zebra"]

BASE = "./adas14/images/test"
CATS = {
    "sign":  ["sign"],
    "cone":  ["tracon", "b2tsm", "sssvc", "utem_cone", "traffcic"],
    "water": ["water"],
    "zebra": ["zebra"],
}
PICK = {"sign": 10, "cone": 12, "water": 8, "zebra": 8}   # 每类挑几张
POOL_PER_PREFIX = 25                            # 每个来源最多抽多少候选


def letterbox(im, new_shape, color=(0, 0, 0)):
    shape = im.shape[:2]
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
    dw, dh = dw / 2, dh / 2
    if shape[::-1] != new_unpad:
        im = cv2.resize(im, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    im = cv2.copyMakeBorder(im, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return im, r, (left, top)


def dfl_np(position):
    n, c, h, w = position.shape
    p_num = 4
    mc = c // p_num
    y = position.reshape(n, p_num, mc, h, w)
    y = np.exp(y - y.max(axis=2, keepdims=True))
    y = y / y.sum(axis=2, keepdims=True)
    acc = np.arange(mc, dtype=np.float32).reshape(1, 1, mc, 1, 1)
    return (y * acc).sum(axis=2)


def box_process(position):
    grid_h, grid_w = position.shape[2:4]
    col, row = np.meshgrid(np.arange(0, grid_w), np.arange(0, grid_h))
    col = col.reshape(1, 1, grid_h, grid_w)
    row = row.reshape(1, 1, grid_h, grid_w)
    grid = np.concatenate((col, row), axis=1)
    stride = np.array([IMG_SIZE // grid_h, IMG_SIZE // grid_w]).reshape(1, 2, 1, 1)
    position = dfl_np(position)
    box_xy = grid + 0.5 - position[:, 0:2, :, :]
    box_xy2 = grid + 0.5 + position[:, 2:4, :, :]
    return np.concatenate((box_xy * stride, box_xy2 * stride), axis=1)


def nms_boxes(boxes, scores):
    x, y = boxes[:, 0], boxes[:, 1]
    w, h = boxes[:, 2] - boxes[:, 0], boxes[:, 3] - boxes[:, 1]
    areas = w * h
    order = scores.argsort()[::-1]
    keep = []
    while order.size > 0:
        i = order[0]
        keep.append(i)
        xx1 = np.maximum(x[i], x[order[1:]])
        yy1 = np.maximum(y[i], y[order[1:]])
        xx2 = np.minimum(x[i] + w[i], x[order[1:]])
        yy2 = np.minimum(y[i] + h[i], y[order[1:]])
        w1 = np.maximum(0.0, xx2 - xx1 + 1e-5)
        h1 = np.maximum(0.0, yy2 - yy1 + 1e-5)
        inter = w1 * h1
        ovr = inter / (areas[i] + areas[order[1:]] - inter)
        inds = np.where(ovr <= NMS_THRESH)[0]
        order = order[inds + 1]
    return np.array(keep)


def post_process(outs):
    regs, clss = [], []
    for o in outs:
        c = o.shape[1]
        if c == len(NAMES):
            clss.append(o)
        elif c % 4 == 0 and c >= 16:
            regs.append(o)
    boxes = [box_process(r) for r in regs]

    def flat(a):
        return a.transpose(0, 2, 3, 1).reshape(-1, a.shape[1])
    boxes = np.concatenate([flat(b) for b in boxes])
    conf = np.concatenate([flat(c) for c in clss])
    cms = np.max(conf, axis=-1)
    cls = np.argmax(conf, axis=-1)
    pos = np.where(cms >= OBJ_THRESH)
    boxes, cls, cms = boxes[pos], cls[pos], cms[pos]
    nboxes, nclasses, nscores = [], [], []
    for c in set(cls.tolist()):
        inds = np.where(cls == c)
        b, cc, s = boxes[inds], cls[inds], cms[inds]
        keep = nms_boxes(b, s)
        if len(keep):
            nboxes.append(b[keep]); nclasses.append(cc[keep]); nscores.append(s[keep])
    if not nclasses:
        return None, None, None
    return np.concatenate(nboxes), np.concatenate(nclasses), np.concatenate(nscores)


def draw(vis, dets):
    for name, s, x1, y1, x2, y2 in dets:
        if name.startswith("pl"):
            col = (0, 0, 255)
        elif name == "cone":
            col = (0, 165, 255)
        elif name == "zebra":
            col = (0, 200, 0)
        else:
            col = (255, 80, 0)
        cv2.rectangle(vis, (x1, y1), (x2, y2), col, 3)
        label = "%s %.2f" % (name, s)
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 1.0, 2)
        yy = max(y1, th + 10)
        cv2.rectangle(vis, (x1, yy - th - 10), (x1 + tw + 8, yy), col, -1)
        cv2.putText(vis, label, (x1 + 4, yy - 6), cv2.FONT_HERSHEY_SIMPLEX, 1.0,
                    (255, 255, 255), 2)
    return vis


def main():
    from rknn.api import RKNN
    os.makedirs(OUT, exist_ok=True)
    rknn = RKNN()
    rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                target_platform="rk3568")
    print("build ...", flush=True)
    rknn.load_onnx(ONNX)
    rknn.build(do_quantization=True, dataset=CALIB)
    rknn.init_runtime()
    print("build done", flush=True)

    results = {k: [] for k in CATS}
    for cat, prefixes in CATS.items():
        pool = []
        for pre in prefixes:
            fs = sorted(glob.glob(os.path.join(BASE, pre + "_*.jpg")))
            pool += random.sample(fs, min(POOL_PER_PREFIX, len(fs)))
        for p in pool:
            src = cv2.imread(p)
            if src is None:
                continue
            img, r, (padx, pady) = letterbox(src, (IMG_SIZE, IMG_SIZE))
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)[None]
            outs = rknn.inference(inputs=[rgb], data_format="nhwc")
            boxes, classes, scores = post_process(outs)
            dets = []
            if boxes is not None:
                for b, cl, s in zip(boxes, classes, scores):
                    x1 = max(0, int((b[0] - padx) / r))
                    y1 = max(0, int((b[1] - pady) / r))
                    x2 = min(src.shape[1], int((b[2] - padx) / r))
                    y2 = min(src.shape[0], int((b[3] - pady) / r))
                    dets.append((NAMES[cl], float(s), x1, y1, x2, y2))
            dets.sort(key=lambda d: -d[1])
            if dets:
                score = len(dets) * 0.3 + max(d[1] for d in dets)
                results[cat].append((score, p, dets, src))
        print("[%s] candidates with dets: %d" % (cat, len(results[cat])), flush=True)

    picked = []
    for cat, n in PICK.items():
        results[cat].sort(key=lambda x: -x[0])
        picked += results[cat][:n]

    for i, (score, p, dets, src) in enumerate(picked):
        vis = draw(src.copy(), dets)
        h = 640
        left = cv2.resize(src, (int(src.shape[1] * h / src.shape[0]), h))
        right = cv2.resize(vis, (int(vis.shape[1] * h / vis.shape[0]), h))
        canvas = np.hstack([left, right])
        name = "%02d_%s" % (i + 1, os.path.basename(p))
        cv2.imwrite(os.path.join(OUT, name), canvas)
        print("%s  dets=%d top=%s" % (name, len(dets),
              " ".join("%s:%.2f" % (d[0], d[1]) for d in dets[:4])), flush=True)
    rknn.release()
    print("DEMO_DONE", flush=True)


if __name__ == "__main__":
    main()
