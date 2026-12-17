import os
import cv2
import numpy as np
import onnxruntime as ort

MODEL = "./weights/ufldv2_culane_res18_320x1600.onnx"
SRC = "./\u6d4b\u8bd5\u7d20\u6750"
OUT = "./\u8f66\u9053\u7ebf\u9a8c\u8bc1/demo"
os.makedirs(OUT, exist_ok=True)

IM = np.array([0.485, 0.456, 0.406], np.float32)
IS = np.array([0.229, 0.224, 0.225], np.float32)

GATE_FRAC = 0.25        # 整线存在性门: 25% 行有效即可
EXIST_THRESH = 0.40     # 单点存在概率阈值
NEAR_ANCHOR = 0.55      # 只保留 row_anchor >= 0.55 的近场锚点

sess = ort.InferenceSession(MODEL, providers=["CPUExecutionProvider"])
inp_name = sess.get_inputs()[0].name
out_names = [o.name for o in sess.get_outputs()]

row_anchor = np.array([0.42 + i * 0.58 / 71 for i in range(72)], np.float32)


def prep(img):
    rh = int(320 / 0.6)
    img = cv2.resize(img, (1600, rh), interpolation=cv2.INTER_LINEAR)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    img = img[rh - 320:, :, :].astype(np.float32) / 255.0
    img = (img - IM) / IS
    return img.transpose(2, 0, 1)[None]


def decode(frame, outs):
    d = dict(zip(out_names, outs))
    loc_row = d["loc_row"][0]      # [200,72,4]
    exist_row = d["exist_row"][0]  # [2,72,4]
    e = np.exp(exist_row - exist_row.max(axis=0, keepdims=True))
    prob_exist = e[1] / e.sum(axis=0)   # [72,4]

    H, W = frame.shape[:2]
    lines = []
    for l in (1, 2):
        mask = (prob_exist[:, l] > EXIST_THRESH) & (row_anchor >= NEAR_ANCHOR)
        if mask.sum() < GATE_FRAC * 72:
            lines.append(None)
            continue
        pts = []
        for k in np.where(mask)[0]:
            logits = loc_row[:, k, l].astype(np.float32)
            logits = logits - logits.max()
            ex = np.exp(logits)
            ex /= ex.sum()
            acc = float((ex * np.arange(200)).sum())
            x = (acc + 0.5) / 199.0 * W
            y = row_anchor[k] * H
            pts.append((x, y))
        lines.append(np.array(pts))
    return lines


def fit_line(pts, H):
    if pts is None or len(pts) < 8:
        return None
    xs, ys = pts[:, 0], pts[:, 1]
    c = np.polyfit(ys, xs, 2)
    res = np.abs(np.polyval(c, ys) - xs)
    keep = res < res.mean() + 2.5 * res.std()
    if keep.sum() < 8:
        keep = np.ones_like(ys, dtype=bool)
    c = np.polyfit(ys[keep], xs[keep], 2)
    yy = np.linspace(ys.min(), ys.max(), 40)
    return np.stack([np.polyval(c, yy), yy], axis=1).astype(np.int32)


COLORS = [(0, 255, 255), (0, 0, 255)]


def run(video, positions, tag):
    cap = cv2.VideoCapture(video)
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    for p in positions:
        cap.set(cv2.CAP_PROP_POS_FRAMES, int(total * p / 8))
        ok, frame = cap.read()
        if not ok:
            continue
        outs = sess.run(None, {inp_name: prep(frame)})
        lines = decode(frame, outs)
        draw = frame.copy()
        for i, l in enumerate(lines):
            fit = fit_line(l, frame.shape[0])
            if fit is None:
                continue
            cv2.polylines(draw, [fit], False, COLORS[i], 4)
        name = os.path.join(OUT, "%s_%d.jpg" % (tag, p))
        cv2.imwrite(name, draw)
        npts = [0 if l is None else len(l) for l in lines]
        print("saved", os.path.basename(name), "| raw pts:", npts)
    cap.release()


run(os.path.join(SRC, "\u9a7e\u9a76_\u9ad8\u901f_40582.mp4"), [1, 2, 3, 5, 6], "\u767d\u5929\u9ad8\u901f")
run(os.path.join(SRC, "\u9a7e\u9a76_\u591c\u95f4\u9ad8\u901f_35277.mp4"), [2, 4, 6], "\u591c\u95f4\u9ad8\u901f")
print("done")
