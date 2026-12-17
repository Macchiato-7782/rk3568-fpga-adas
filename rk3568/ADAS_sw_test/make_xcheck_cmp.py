# -*- coding: utf-8 -*-
# make_xcheck_cmp.py : C++(App) 与 Python(参考) 曲线实现逐值比对
#   参考实现与 C++ 完全同算法: 最近秩百分位(nth_element 同口径), cvRound 同口径
import os
import numpy as np
import cv2

DESK = r"."
NET  = os.path.join(DESK, "\u589e\u5f3a\u6548\u679c\u9884\u89c8", "\u7f51\u7edc\u7d20\u6750")
APP  = os.path.join(DESK, "userdata", "ADAS_sw_test")

def wb_gains(small, strength):
    b = max(small[:, :, 0].mean(), 1e-3)
    g = max(small[:, :, 1].mean(), 1e-3)
    r = max(small[:, :, 2].mean(), 1e-3)
    m = (b + g + r) / 3.0
    return (np.clip(1.0 + (m/r - 1.0)*strength, 0.80, 1.25),
            np.clip(1.0 + (m/g - 1.0)*strength, 0.80, 1.25),
            np.clip(1.0 + (m/b - 1.0)*strength, 0.80, 1.25))

def rnd_u8(x):
    return int(round(x)) & 0xFF

def lut_lift(b, g):
    out = np.zeros(256, np.uint8)
    for i in range(256):
        x = (i - b) / (255.0 - b)
        if x < 0: x = 0.0
        y = 255.0 * (x ** g)
        out[i] = min(255, max(0, int(np.floor(y + 0.5))))
    return out

def lut_hidr(b, gL, knee, gH):
    out = np.zeros(256, np.uint8)
    for i in range(256):
        x = (i - b) / (255.0 - b)
        if x < 0: x = 0.0
        y = x ** gL
        k = knee / 255.0
        o = y if y < k else k + (1.0 - k) * (((y - k) / (1.0 - k)) ** gH)
        out[i] = min(255, max(0, int(np.floor(o * 255.0 + 0.5))))
    return out

def lut_gain_fold(lut, gain):
    out = np.zeros(256, np.uint8)
    for i in range(256):
        j = int(i * gain + 0.5)
        j = min(255, max(0, j))
        out[i] = lut[j]
    return out

def lut_stretch_nearest(small, plo=3.0, phi=97.0):
    y = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY).astype(np.uint8)
    v = np.sort(y.ravel())
    n = v.size
    lo = float(v[int((plo/100.0)*(n-1))])
    hi = float(v[int((phi/100.0)*(n-1))])
    if hi - lo < 8.0: hi = lo + 8.0
    out = np.zeros(256, np.uint8)
    for i in range(256):
        x = (i - lo) / (hi - lo)
        x = min(1.0, max(0.0, x))
        out[i] = int(x * 255.0 + 0.5)
    return out

def ref_luts(img_path, sc):
    img = cv2.imdecode(np.fromfile(img_path, dtype=np.uint8), cv2.IMREAD_COLOR)
    img = cv2.resize(img, (1280, 720))
    small = cv2.resize(img, (320, 180), interpolation=cv2.INTER_NEAREST)
    lr = lut_lift(12, 0.42) if sc == 1 else (lut_lift(9, 0.52) if sc == 2 else
         (lut_lift(9, 0.45) if sc == 6 else None))
    if sc == 1:
        gr, gg, gb = wb_gains(small, 0.45)
        return lut_gain_fold(lr, gr), lut_gain_fold(lr.copy(), gg), lut_gain_fold(lr.copy(), gb)
    if sc in (2, 6):
        st = 0.35
        gr, gg, gb = wb_gains(small, st)
        return lut_gain_fold(lr, gr), lut_gain_fold(lr.copy(), gg), lut_gain_fold(lr.copy(), gb)
    if sc in (3, 5):
        l = lut_hidr(6, 0.72, 150, 1.9)
        return l, l.copy(), l.copy()
    if sc == 4:
        gr, gg, gb = wb_gains(small, 0.70)
        ch = [small[:, :, 0].astype(np.float64), small[:, :, 1].astype(np.float64), small[:, :, 2].astype(np.float64)]
        ch[0] = np.clip(np.round(ch[0]*gb), 0, 255)
        ch[1] = np.clip(np.round(ch[1]*gg), 0, 255)
        ch[2] = np.clip(np.round(ch[2]*gr), 0, 255)
        wb = np.dstack([ch[0], ch[1], ch[2]]).astype(np.uint8)
        l = lut_stretch_nearest(wb)
        return l, l.copy(), l.copy()
    l = np.arange(256, dtype=np.uint8)
    return l, l.copy(), l.copy()

CASES = [("night", "night_1.jpg", 1), ("hidr", "exit_2.jpg", 3), ("haze", "fog_1.jpg", 4)]
all_ok = True
for key, fn, sc in CASES:
    cpath = os.path.join(APP, "x_c_%s.txt" % key)
    if not os.path.exists(cpath):
        print("[SKIP] 缺 C++ 输出:", key); continue
    cvals = []
    with open(cpath) as f:
        for line in f:
            p = line.split()
            if len(p) == 4:
                cvals.append([int(p[1]), int(p[2]), int(p[3])])
    cvals = np.array(cvals, dtype=np.int16)
    r, g, b = ref_luts(os.path.join(NET, fn), sc)
    ref = np.stack([r, g, b], axis=1).astype(np.int16)
    if cvals.shape != ref.shape:
        print("[%s] 形状不符: c=%s py=%s" % (key, cvals.shape, ref.shape)); all_ok = False; continue
    d = np.abs(cvals - ref)
    nbad = int((d > 1).sum())
    print("[%s] 最大偏差=%d, |diff|>1 的点=%d/768 %s" %
          (key, int(d.max()), nbad, "OK" if nbad == 0 else "**差异**"))
    if nbad:
        idx = np.argwhere(d > 1)[:5]
        for i, j in idx:
            print("   in=%d ch=%d C++=%d Py=%d" % (i, j, cvals[i, j], ref[i, j]))
        all_ok = False
print("\nXCHECK: %s" % ("ALL MATCH" if all_ok else "HAS DIFFS"))
