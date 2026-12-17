#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""构建 adas14 数据集 (640 版):
   0-10: pl20/30/40/50/60/70/80/90/100/110/120
   11: cone  12: water_barrier  13: zebra
   来源: 现有 adas/ 过滤重映射 + 斑马线两个 Roboflow 源
"""
import os, glob, shutil, random, re

random.seed(42)
BASE = os.path.dirname(os.path.abspath(__file__))
ADAS = os.path.join(BASE, "adas")
DS = os.path.join(BASE, "datasets")
OUT = os.path.join(BASE, "adas14")

# adas(19类) -> adas14(14类)
CLASS_MAP = {3: 0, 5: 1, 7: 2, 8: 3, 9: 4, 11: 5, 12: 6, 13: 7, 14: 8, 15: 9, 16: 10,
             17: 11, 18: 12}
ZEBRA = 13
NAMES = ["pl20", "pl30", "pl40", "pl50", "pl60", "pl70", "pl80", "pl90", "pl100",
         "pl110", "pl120", "cone", "water_barrier", "zebra"]
ZIDX = [0]


def ensure_dirs():
    for sp in ("train", "val", "test"):
        os.makedirs(os.path.join(OUT, "images", sp), exist_ok=True)
        os.makedirs(os.path.join(OUT, "labels", sp), exist_ok=True)


def copy_adas():
    n = {}
    for sp in ("train", "val", "test"):
        cnt = 0
        for lf in sorted(glob.glob(os.path.join(ADAS, "labels", sp, "*.txt"))):
            stem = os.path.splitext(os.path.basename(lf))[0]
            img = None
            for e in (".jpg", ".jpeg", ".png", ".JPG"):
                p = os.path.join(ADAS, "images", sp, stem + e)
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
                if c not in CLASS_MAP:
                    continue
                lines.append("%d %s" % (CLASS_MAP[c], " ".join(t[1:5])))
            if not lines:
                continue
            shutil.copy(img, os.path.join(OUT, "images", sp, os.path.basename(img)))
            with open(os.path.join(OUT, "labels", sp, stem + ".txt"), "w") as f:
                f.write("\n".join(lines) + "\n")
            cnt += 1
        n[sp] = cnt
    print("[adas remap] train=%d val=%d test=%d" % (n["train"], n["val"], n["test"]))


def orig_base(fname):
    return re.sub(r"\.rf\.[0-9a-f]+", "", fname)


def add_zebra(name, targets):
    pairs = [(os.path.join(DS, name, s, "images"), os.path.join(DS, name, s, "labels"))
             for s in ("train", "valid", "test")]
    items = []
    for idir, ldir in pairs:
        for lf in sorted(glob.glob(os.path.join(ldir, "*.txt"))):
            stem = os.path.splitext(os.path.basename(lf))[0]
            img = None
            for e in (".jpg", ".jpeg", ".png", ".JPG"):
                p = os.path.join(idir, stem + e)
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
                lines.append("%d %s" % (ZEBRA, " ".join(t[1:5])))
            if lines:
                items.append((img, lines))
    seen, ded = set(), []
    for img, lines in items:
        b = orig_base(os.path.basename(img))
        if b in seen:
            continue
        seen.add(b)
        ded.append((img, lines))
    random.shuffle(ded)
    tr, va, te = targets
    tr_i = ded[:min(tr, len(ded))]
    rest = ded[len(tr_i):]
    va_i = rest[:min(va, len(rest))]
    rest = rest[len(va_i):]
    te_i = rest[:min(te, len(rest))]
    for sp, lst in (("train", tr_i), ("val", va_i), ("test", te_i)):
        for img, lines in lst:
            ext = os.path.splitext(img)[1].lower()
            nm = "zebra_%06d%s" % (ZIDX[0], ext)
            shutil.copy(img, os.path.join(OUT, "images", sp, nm))
            with open(os.path.join(OUT, "labels", sp, "zebra_%06d.txt" % ZIDX[0]), "w") as f:
                f.write("\n".join(lines) + "\n")
            ZIDX[0] += 1
    print("[%s] unique=%d -> train=%d val=%d test=%d" % (name, len(ded), len(tr_i), len(va_i), len(te_i)))


def write_yaml():
    y = ("path: %s\ntrain: images/train\nval: images/val\ntest: images/test\nnc: 14\nnames:\n" % OUT)
    y += "\n".join("  %d: %s" % (i, n) for i, n in enumerate(NAMES))
    open(os.path.join(OUT, "adas14.yaml"), "w").write(y + "\n")
    print("[yaml]", os.path.join(OUT, "adas14.yaml"))


def write_calib():
    def pick(sp, tags, n):
        fs = []
        for t in tags:
            fs += sorted(glob.glob(os.path.join(OUT, "images", sp, t + "_*")))
        random.shuffle(fs)
        return fs[:n]
    calib = (pick("train", ["sign"], 120)
             + pick("train", ["tracon", "b2tsm", "sssvc", "utem_cone", "traffcic"], 30)
             + pick("train", ["water"], 25)
             + pick("train", ["zebra"], 25))
    random.shuffle(calib)
    open(os.path.join(OUT, "adas14_calib.txt"), "w").write("\n".join(calib) + "\n")
    print("[calib] %d imgs" % len(calib))


if __name__ == "__main__":
    ensure_dirs()
    copy_adas()
    add_zebra("zebra_crosswalkplan", (1000, 150, 150))
    add_zebra("zebra_ds2", (700, 100, 100))
    write_yaml()
    write_calib()
    for sp in ("train", "val", "test"):
        print("[final]", sp, "images=%d" % len(glob.glob(os.path.join(OUT, "images", sp, "*"))))
