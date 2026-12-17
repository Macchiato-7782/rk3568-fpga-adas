import os
import glob
import cv2
import numpy as np
import onnxruntime as ort

MODEL = "./weights/ufldv2_culane_res18_320x1600.onnx"
SRC = "./\u8f66\u9053\u7ebf\u9a8c\u8bc1"
OUT = os.path.join(SRC, "\u865a\u5b9e\u5224\u5b9a\u7ed3\u679c2")
os.makedirs(OUT, exist_ok=True)

IM = np.array([0.485, 0.456, 0.406], np.float32)
IS = np.array([0.229, 0.224, 0.225], np.float32)
row_anchor = np.array([0.42 + i * 0.58 / 71 for i in range(72)], np.float32)

GATE_VALID = 36          # 整线门: 50% (72*0.5)
EXIST_THRESH = 0.40
NEAR_ANCHOR = 0.55
SNAP_BAND = 25
MIN_GAP_LEN = 4          # 缺口最少 4 个采样点
MIN_GAPS = 2
SOLID_OCC = 0.80
ADAPT_RATIO = 0.35       # 亮度 >= 线中位亮度的 35% 算"亮"

sess = ort.InferenceSession(MODEL, providers=["CPUExecutionProvider"])
inp_name = sess.get_inputs()[0].name
out_names = [o.name for o in sess.get_outputs()]


def prep(img):
    rh = int(320 / 0.6)
    img = cv2.resize(img, (1600, rh), interpolation=cv2.INTER_LINEAR)
    img = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
    img = img[rh - 320:, :, :].astype(np.float32) / 255.0
    img = (img - IM) / IS
    return img.transpose(2, 0, 1)[None]


def lane_points(frame, outs, l):
    d = dict(zip(out_names, outs))
    loc_row = d["loc_row"][0]
    e = np.exp(d["exist_row"][0] - d["exist_row"][0].max(axis=0, keepdims=True))
    prob = e[1] / e.sum(axis=0)
    H, W = frame.shape[:2]
    mask = (prob[:, l] > EXIST_THRESH) & (row_anchor >= NEAR_ANCHOR)
    if mask.sum() < GATE_VALID:
        return None
    pts = []
    for k in np.where(mask)[0]:
        lg = loc_row[:, k, l].astype(np.float32)
        lg -= lg.max()
        ex = np.exp(lg)
        ex /= ex.sum()
        acc = float((ex * np.arange(200)).sum())
        pts.append(((acc + 0.5) / 199.0 * W, row_anchor[k] * H))
    return np.array(pts)


def fit_quad(pts):
    xs, ys = pts[:, 0].astype(np.float64), pts[:, 1].astype(np.float64)
    c = np.polyfit(ys - ys.min(), xs, 2)
    res = np.abs(np.polyval(c, ys - ys.min()) - xs)
    keep = np.where(res < res.mean() + 2.5 * res.std())[0]
    if len(keep) >= 8:
        xs, ys = xs[keep], ys[keep]
        c = np.polyfit(ys - ys.min(), xs, 2)
    return c, ys.min(), ys.max()


def weights_at(frame, xi, yi):
    H, W = frame.shape[:2]
    y0c, y1c = max(0, yi - 2), min(H - 1, yi + 2)
    best_w = 0
    for dx in range(-SNAP_BAND, SNAP_BAND + 1):
        xx = xi + dx
        if xx < 0 or xx >= W:
            continue
        px = frame[y0c:y1c + 1, xx, :].astype(int)
        B, G, R = px[:, 0], px[:, 1], px[:, 2]
        w = int(((B > 150) & (G > 150) & (R > 150)).sum() * 3 +
                ((R > 110) & (G > 90) & (B < 110) & ((R - B) > 30)).sum() * 2)
        if w > best_w:
            best_w = w
    return best_w


def dash_type(frame, pts):
    if pts is None or len(pts) < 12:
        return "FEW", None, None
    ws = [weights_at(frame, int(round(x)), int(round(y))) for (x, y) in pts]
    ws = np.array(ws)
    nz = ws[ws > 0]
    w_med = float(np.median(nz)) if len(nz) > 0 else 0.0
    if w_med < 4:
        return "UNKNOWN", None, 0.0
    bright = ws >= ADAPT_RATIO * w_med
    marks = [(bool(b), int(ws[i])) for i, b in enumerate(bright)]
    n = len(pts)
    bright_cnt = int(bright.sum())
    gaps = 0
    maxgap = 0
    run = 0
    for b in bright:
        if not b:
            run += 1
        else:
            if run >= MIN_GAP_LEN:
                gaps += 1
                maxgap = max(maxgap, run)
            run = 0
    if run >= MIN_GAP_LEN:
        gaps += 1
        maxgap = max(maxgap, run)
    occ = bright_cnt / n
    if gaps >= MIN_GAPS and maxgap >= MIN_GAP_LEN:
        return "DASHED", marks, occ
    if occ >= SOLID_OCC:
        return "SOLID", marks, occ
    return "UNKNOWN", marks, occ


def draw_dashed(img, fit, col, th):
    for p in range(1, len(fit)):
        a, b = fit[p - 1], fit[p]
        ln = np.hypot(float(b[0] - a[0]), float(b[1] - a[1]))
        if ln < 1:
            continue
        d = 0.0
        while d < ln:
            d2 = min(d + 8.0, ln)
            p1 = (int(a[0] + (b[0] - a[0]) * d / ln), int(a[1] + (b[1] - a[1]) * d / ln))
            p2 = (int(a[0] + (b[0] - a[0]) * d2 / ln), int(a[1] + (b[1] - a[1]) * d2 / ln))
            cv2.line(img, p1, p2, col, th)
            d += 14.0


TYPE_COLOR = {"SOLID": (0, 0, 255), "DASHED": (0, 255, 0), "UNKNOWN": (128, 128, 128)}

for p in sorted(glob.glob(os.path.join(SRC, "*.jpg")) + glob.glob(os.path.join(SRC, "*.jpeg"))):
    frame = cv2.imread(p)
    if frame is None:
        continue
    outs = sess.run(None, {inp_name: prep(frame)})
    draw = frame.copy()
    info = []
    for l in (1, 2):
        pts = lane_points(frame, outs, l)
        t, marks, occ = dash_type(frame, pts)
        info.append("%s:%s" % ("L" if l == 1 else "R", t))
        if pts is None:
            continue
        c, ymin, ymax = fit_quad(pts)
        yy = np.linspace(ymin, ymax, 40)
        xx = np.polyval(c, yy - ymin)
        fit = np.stack([xx, yy], axis=1).astype(np.int32)
        if t in TYPE_COLOR:
            if t == "DASHED":
                draw_dashed(draw, fit, TYPE_COLOR[t], 4)
            else:
                cv2.polylines(draw, [fit], False, TYPE_COLOR[t], 4)
        if marks is not None:
            for (x, y), (b, w) in zip(pts, marks):
                col = (0, 255, 0) if b else (0, 0, 255)
                cv2.circle(draw, (int(round(x)), int(round(y))), 4, col, -1 if b else 2)
    txt = "  |  ".join(info)
    cv2.putText(draw, txt, (20, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 0), 2)
    name = os.path.splitext(os.path.basename(p))[0] + "_诊断.jpg"
    cv2.imwrite(os.path.join(OUT, name), draw)
    print("%-28s %s" % (os.path.basename(p)[:28], txt))
print("done ->", OUT)
