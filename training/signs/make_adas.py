#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""合并 19 类数据集:
   0-16 限速牌 (tt100k_pl 原样) + 17 锥桶 + 18 水马 -> sign_model/adas/
   来源: TraCon / trafficcone-b2tsm / sssvc-cone / utem-cone / traffciccone / utem-water(barrier-qj7tx)
"""
import os, glob, shutil, random, re
from collections import defaultdict

random.seed(42)
BASE = os.path.dirname(os.path.abspath(__file__))
DS = os.path.join(BASE, "datasets")
OUT = os.path.join(BASE, "adas")

CONE, WATER = 17, 18
NAMES = ["pl5", "pl10", "pl15", "pl20", "pl25", "pl30", "pl35", "pl40", "pl50",
         "pl60", "pl65", "pl70", "pl80", "pl90", "pl100", "pl110", "pl120",
         "cone", "water_barrier"]

# 各源目标 (train, val, test) 上限
TARGETS = {
    "tracon":    (400, 70, 70),
    "b2tsm":     (700, 100, 80),
    "sssvc":     (300, 80, 50),
    "utem_cone": (150, 30, 20),
    "traffcic":  (1200, 200, 150),
}
WATER_TARGET = (700, 60, 50)   # 去重后上限; train 再 x2 过采样


def orig_base(fname):
    return re.sub(r"\.rf\.[0-9a-f]+", "", fname)


def ensure_dirs():
    for sp in ("train", "val", "test"):
        os.makedirs(os.path.join(OUT, "images", sp), exist_ok=True)
        os.makedirs(os.path.join(OUT, "labels", sp), exist_ok=True)


def put(tag, sp, img, lines, idx):
    ext = os.path.splitext(img)[1].lower()
    name = "%s_%06d%s" % (tag, idx, ext)
    shutil.copy(img, os.path.join(OUT, "images", sp, name))
    with open(os.path.join(OUT, "labels", sp, "%s_%06d.txt" % (tag, idx)), "w") as f:
        f.write("\n".join(lines) + "\n")


def collect(pairs, class_map):
    """pairs: [(img_dir, lbl_dir)]; 支持 bbox 与多边形(转bbox); 返回 [(img, lines)]"""
    out = []
    for idir, ldir in pairs:
        for lf in sorted(glob.glob(os.path.join(ldir, "*.txt"))):
            stem = os.path.splitext(os.path.basename(lf))[0]
            img = None
            for ext in (".jpg", ".jpeg", ".png", ".JPG"):
                p = os.path.join(idir, stem + ext)
                if os.path.exists(p):
                    img = p
                    break
            if not img:
                continue
            lines = []
            for ln in open(lf):
                t = ln.split()
                if len(t) < 5:
                    continue
                c = int(float(t[0]))
                if c not in class_map:
                    continue
                nc = class_map[c]
                vals = [float(x) for x in t[1:]]
                if len(vals) == 4:
                    x, y, w, h = vals
                    if w > 0 and h > 0:
                        lines.append("%d %.6f %.6f %.6f %.6f" % (nc, x, y, w, h))
                elif len(vals) >= 6 and len(vals) % 2 == 0:
                    xs, ys = vals[0::2], vals[1::2]
                    x1, x2 = min(xs), max(xs)
                    y1, y2 = min(ys), max(ys)
                    if x2 > x1 and y2 > y1:
                        lines.append("%d %.6f %.6f %.6f %.6f"
                                     % (nc, (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1))
            if lines:
                out.append((img, lines))
    return out


def dedup_by_base(items):
    seen, out = set(), []
    for img, lines in items:
        b = orig_base(os.path.basename(img))
        if b in seen:
            continue
        seen.add(b)
        out.append((img, lines))
    return out


def split3(items, targets):
    random.shuffle(items)
    tr, va, te = targets
    tr_i = items[:min(tr, len(items))]
    rest = items[len(tr_i):]
    va_i = rest[:min(va, len(rest))]
    rest = rest[len(va_i):]
    te_i = rest[:min(te, len(rest))]
    return tr_i, va_i, te_i


def add_source(tag, pairs, class_map, targets):
    items = dedup_by_base(collect(pairs, class_map))
    tr_i, va_i, te_i = split3(items, targets)
    idx = 0
    for sp, lst in (("train", tr_i), ("val", va_i), ("test", te_i)):
        for img, lines in lst:
            put(tag, sp, img, lines, idx)
            idx += 1
    print("[%s] unique=%d -> train=%d val=%d test=%d" % (tag, len(items), len(tr_i), len(va_i), len(te_i)))
    return len(tr_i), len(va_i), len(te_i)


def copy_signs():
    n = defaultdict(int)
    for sp in ("train", "val", "test"):
        idir = os.path.join(BASE, "tt100k_pl", "images", sp)
        ldir = os.path.join(BASE, "tt100k_pl", "labels", sp)
        idx = 0
        for lf in sorted(glob.glob(os.path.join(ldir, "*.txt"))):
            stem = os.path.splitext(os.path.basename(lf))[0]
            img = os.path.join(idir, stem + ".jpg")
            if not os.path.exists(img):
                continue
            lines = [l.strip() for l in open(lf) if l.strip()]
            if not lines:
                continue
            put("sign", sp, img, lines, idx)
            idx += 1
        n[sp] = idx
    print("[sign] train=%d val=%d test=%d" % (n["train"], n["val"], n["test"]))


def add_water():
    pairs = [(os.path.join(DS, "water_utem_barrier", s, "images"),
              os.path.join(DS, "water_utem_barrier", s, "labels"))
             for s in ("train", "valid", "test")]
    items = dedup_by_base(collect(pairs, {0: WATER}))   # 只取 class0 = 水马
    random.shuffle(items)
    n = len(items)
    nva = min(50, max(1, n // 8))
    nte = min(40, max(1, n // 8))
    va_i = items[:nva]
    te_i = items[nva:nva + nte]
    tr_i = items[nva + nte:]
    idx = 0
    for img, lines in tr_i:          # 训练集 x2 过采样
        put("water", "train", img, lines, idx); idx += 1
    for img, lines in tr_i:
        put("water", "train", img, lines, idx); idx += 1
    for sp, lst in (("val", va_i), ("test", te_i)):
        for img, lines in lst:
            put("water", sp, img, lines, idx); idx += 1
    print("[water] unique=%d -> train=%d(x2) val=%d test=%d" % (n, len(tr_i), len(va_i), len(te_i)))


def write_yaml():
    y = ("path: %s\ntrain: images/train\nval: images/val\ntest: images/test\nnc: 19\nnames:\n" % OUT)
    y += "\n".join("  %d: %s" % (i, n) for i, n in enumerate(NAMES))
    open(os.path.join(OUT, "adas.yaml"), "w").write(y + "\n")
    print("[yaml]", os.path.join(OUT, "adas.yaml"))


def write_calib():
    def pick(sp, tag, n):
        fs = sorted(glob.glob(os.path.join(OUT, "images", sp, tag + "_*")))
        random.shuffle(fs)
        return fs[:n]

    def pick_multi(sp, tags, n):
        fs = []
        for t in tags:
            fs += sorted(glob.glob(os.path.join(OUT, "images", sp, t + "_*")))
        random.shuffle(fs)
        return fs[:n]

    cone_tags = ["tracon", "b2tsm", "sssvc", "utem_cone", "traffcic"]
    calib = pick("train", "sign", 150) + pick_multi("train", cone_tags, 30) + pick("train", "water", 20)
    random.shuffle(calib)
    with open(os.path.join(OUT, "adas_calib.txt"), "w") as f:
        f.write("\n".join(calib) + "\n")
    print("[calib] %d imgs -> adas_calib.txt" % len(calib))


def main():
    ensure_dirs()
    copy_signs()
    add_source("tracon", [(os.path.join(DS, "TraCon", "Cone-Detection-main", "TraCon_dataset", "images", s),
                           os.path.join(DS, "TraCon", "Cone-Detection-main", "TraCon_dataset", "labels", s))
                          for s in ("train", "val", "test")],
               {0: CONE}, TARGETS["tracon"])
    add_source("b2tsm", [(os.path.join(DS, "cone_b2tsm", s, "images"),
                          os.path.join(DS, "cone_b2tsm", s, "labels"))
                         for s in ("train", "valid", "test")],
               {1: CONE}, TARGETS["b2tsm"])          # 1=cone, 0=blue 2=yellow 丢弃
    add_source("sssvc", [(os.path.join(DS, "cone_sssvc", s, "images"),
                          os.path.join(DS, "cone_sssvc", s, "labels"))
                         for s in ("train", "valid", "test")],
               {0: CONE}, TARGETS["sssvc"])
    add_source("utem_cone", [(os.path.join(DS, "cone_utem", s, "images"),
                              os.path.join(DS, "cone_utem", s, "labels"))
                             for s in ("train", "valid", "test")],
               {0: CONE, 1: CONE}, TARGETS["utem_cone"])
    add_source("traffcic", [(os.path.join(DS, "cone_traffciccone", s, "images"),
                             os.path.join(DS, "cone_traffciccone", s, "labels"))
                            for s in ("train", "valid", "test")],
               {0: CONE}, TARGETS["traffcic"])
    add_water()
    write_yaml()
    write_calib()
    # 统计
    for sp in ("train", "val", "test"):
        n_img = len(glob.glob(os.path.join(OUT, "images", sp, "*")))
        n_lbl = len(glob.glob(os.path.join(OUT, "labels", sp, "*")))
        print("[final] %s images=%d labels=%d" % (sp, n_img, n_lbl))


if __name__ == "__main__":
    main()
