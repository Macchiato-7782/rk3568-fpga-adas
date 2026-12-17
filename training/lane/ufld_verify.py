import sys
import cv2
import numpy as np
import onnxruntime as ort

IMG_H, IMG_W = 320, 1600
CROP = 0.6
MEAN = np.array([0.485, 0.456, 0.406], dtype=np.float32)
STD = np.array([0.229, 0.224, 0.225], dtype=np.float32)


def preprocess(img_bgr):
    rh = int(IMG_H / CROP)
    img = cv2.resize(img_bgr, (IMG_W, rh), interpolation=cv2.INTER_LINEAR)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    img = img[rh - IMG_H:, :, :]
    img = img.astype(np.float32) / 255.0
    img = (img - MEAN) / STD
    return img.transpose(2, 0, 1)[None]


def softmax_neighbor(logits, idx, n):
    lo = max(0, idx - 1)
    hi = min(n - 1, idx) + 1
    vals = logits[lo:hi].astype(np.float32)
    vals = np.exp(vals - vals.max())
    vals = vals / vals.sum()
    idxs = np.arange(lo, hi, dtype=np.float32)
    return float((vals * idxs).sum())


def postprocess(loc_row, loc_col, exist_row, exist_col):
    max_idx_row = loc_row.argmax(axis=1)
    max_idx_col = loc_col.argmax(axis=1)
    valid_row = exist_row.argmax(axis=1)
    valid_col = exist_col.argmax(axis=1)
    n_grid_row = loc_row.shape[1]
    n_cls_row = loc_row.shape[2]
    n_grid_col = loc_col.shape[1]
    n_cls_col = loc_col.shape[2]
    lines = [[] for _ in range(4)]
    row_anchor = [0.42 + i * (1.0 - 0.42) / (n_cls_row - 1) for i in range(n_cls_row)]
    col_anchor = [i / (n_cls_col - 1) for i in range(n_cls_col)]
    for i in (1, 2):
        if valid_row[0, :, i].sum() > n_cls_row * 0.5:
            for k in range(n_cls_row):
                if valid_row[0, k, i]:
                    idx = int(max_idx_row[0, k, i])
                    out = softmax_neighbor(loc_row[0, :, k, i], idx, n_grid_row)
                    x = (out + 0.5) / (n_grid_row - 1)
                    y = row_anchor[k]
                    lines[i].append((x, y))
    for i in (0, 3):
        if valid_col[0, :, i].sum() > n_cls_col / 4:
            for k in range(n_cls_col):
                if valid_col[0, k, i]:
                    idx = int(max_idx_col[0, k, i])
                    out = softmax_neighbor(loc_col[0, :, k, i], idx, n_grid_col)
                    y = (out + 0.5) / (n_grid_col - 1)
                    x = col_anchor[k]
                    lines[i].append((x, y))
    return lines


def main():
    model_path = sys.argv[1]
    img_path = sys.argv[2]
    out_path = sys.argv[3]

    sess = ort.InferenceSession(model_path, providers=["CPUExecutionProvider"])
    input_name = sess.get_inputs()[0].name
    out_names = [o.name for o in sess.get_outputs()]
    print("input:", input_name, sess.get_inputs()[0].shape)
    print("outputs:", out_names, [tuple(o.shape) for o in sess.get_outputs()])

    img = cv2.imread(img_path)
    H, W = img.shape[:2]
    print("image:", W, "x", H)

    inp = preprocess(img)
    outs = sess.run(None, {input_name: inp})
    d = dict(zip(out_names, outs))
    lines = postprocess(d["loc_row"], d["loc_col"], d["exist_row"], d["exist_col"])

    print("points per lane:", [len(l) for l in lines])
    draw = img.copy()
    colors = [(0, 0, 255), (0, 255, 255), (255, 0, 0), (255, 255, 0)]
    for li, c in zip(lines, colors):
        for x, y in li:
            cv2.circle(draw, (int(x * W), int(y * H)), 4, c, -1)
    cv2.imwrite(out_path, draw)
    print("saved:", out_path)


if __name__ == "__main__":
    main()
