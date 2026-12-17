#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""ADAS 14类 rknn 模型 PC 端模拟测试 (rknn-toolkit2 仿真)
用法: python3 adas14_rknn_test.py <model.rknn> <img_dir> <out_dir>
"""
import os, sys, glob
import numpy as np
import cv2

MODEL = sys.argv[1]
IMG_DIR = sys.argv[2]
OUT_DIR = sys.argv[3]
IMG_SIZE = 640
OBJ_THRESH = float(os.environ.get("OBJ_THRESH", "0.30"))
NMS_THRESH = 0.45

NAMES = ["pl20", "pl30", "pl40", "pl50", "pl60", "pl70", "pl80", "pl90", "pl100",
         "pl110", "pl120", "cone", "water_barrier", "zebra"]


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


def filter_boxes(boxes, box_confidences):
    box_confidences = box_confidences.reshape(-1)
    class_max_score = np.max(box_confidences.reshape(-1, len(NAMES)), axis=-1)
    classes = np.argmax(box_confidences.reshape(-1, len(NAMES)), axis=-1)
    pos = np.where(class_max_score >= OBJ_THRESH)
    return boxes[pos], classes[pos], class_max_score[pos], float(class_max_score.max())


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
    classes_conf = clss

    def flat(a):
        return a.transpose(0, 2, 3, 1).reshape(-1, a.shape[1])
    boxes = np.concatenate([flat(b) for b in boxes])
    classes_conf = np.concatenate([flat(c) for c in classes_conf])
    boxes, classes, scores, maxs = filter_boxes(boxes, classes_conf)
    nboxes, nclasses, nscores = [], [], []
    for c in set(classes.tolist()):
        inds = np.where(classes == c)
        b, cc, s = boxes[inds], classes[inds], scores[inds]
        keep = nms_boxes(b, s)
        if len(keep):
            nboxes.append(b[keep]); nclasses.append(cc[keep]); nscores.append(s[keep])
    if not nclasses:
        return None, None, None, maxs
    return np.concatenate(nboxes), np.concatenate(nclasses), np.concatenate(nscores), maxs


def main():
    from rknn.api import RKNN
    os.makedirs(OUT_DIR, exist_ok=True)
    rknn = RKNN()
    if MODEL.endswith(".onnx"):
        calib = sys.argv[4] if len(sys.argv) > 4 else None
        assert calib, "onnx 模式需要 calib.txt"
        rknn.config(mean_values=[[0, 0, 0]], std_values=[[255, 255, 255]],
                    target_platform="rk3568")
        print("load_onnx:", MODEL, flush=True)
        rknn.load_onnx(MODEL)
        print("build(do_quantization=True) ...", flush=True)
        rknn.build(do_quantization=True, dataset=calib)
        print("build done", flush=True)
    else:
        rknn.load_rknn(MODEL)
    rknn.init_runtime()
    imgs = []
    for ext in ("*.jpg", "*.jpeg", "*.png"):
        imgs += sorted(glob.glob(os.path.join(IMG_DIR, ext)))
    print("test images:", len(imgs), flush=True)
    printed_shapes = False
    for p in imgs:
        src = cv2.imread(p)
        if src is None:
            continue
        img, r, (padx, pady) = letterbox(src, (IMG_SIZE, IMG_SIZE))
        rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
        outs = rknn.inference(inputs=[rgb], data_format="nhwc")
        if not printed_shapes:
            print("output shapes:", [o.shape for o in outs], flush=True)
            printed_shapes = True
        boxes, classes, scores, maxs = post_process(outs)
        vis = src.copy()
        dets = []
        if boxes is not None:
            for b, cl, s in zip(boxes, classes, scores):
                x1 = (b[0] - padx) / r
                y1 = (b[1] - pady) / r
                x2 = (b[2] - padx) / r
                y2 = (b[3] - pady) / r
                x1, y1 = max(0, int(x1)), max(0, int(y1))
                x2, y2 = min(src.shape[1], int(x2)), min(src.shape[0], int(y2))
                dets.append((NAMES[cl], float(s), x1, y1, x2, y2))
        dets.sort(key=lambda d: -d[1])
        for name, s, x1, y1, x2, y2 in dets:
            col = (0, 0, 255) if name.startswith("pl") else ((0, 165, 255) if name == "cone" else (255, 0, 0))
            cv2.rectangle(vis, (x1, y1), (x2, y2), col, 2)
            cv2.putText(vis, "%s %.2f" % (name, s), (x1, max(20, y1 - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
        out = os.path.join(OUT_DIR, os.path.basename(p))
        cv2.imwrite(out, vis)
        print("%-42s dets=%d maxs=%.3f %s" % (os.path.basename(p), len(dets), maxs,
              " ".join("%s:%.2f" % (d[0], d[1]) for d in dets[:6])), flush=True)
    rknn.release()
    print("TEST_DONE")


if __name__ == "__main__":
    main()
