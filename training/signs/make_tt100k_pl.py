#!/usr/bin/env python3
#==============================================================================
# make_tt100k_pl.py : 从 TT100K/data.zip 直接抽"含限速类 pl* 的图像"
#   -> YOLO 数据集(17类) + yaml + 量化标定集(不解压全部 19GB, 快)
#   输出: sign_model/tt100k_pl/{images,labels}/{train,val,test}
#         sign_model/tt100k_pl/tt100k_pl.yaml
#         sign_model/tt100k_pl/sign_calib.txt
#==============================================================================
import json, io, zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
ZIP  = ROOT / "TT100K" / "data.zip"
OUT  = ROOT / "tt100k_pl"

PL = ["pl5", "pl10", "pl15", "pl20", "pl25", "pl30", "pl35", "pl40",
      "pl50", "pl60", "pl65", "pl70", "pl80", "pl90", "pl100", "pl110", "pl120"]
CLS = {name: i for i, name in enumerate(PL)}
CALIB_N = 200


def zip_read(z, path):
    for cand in (path, "data/" + path.lstrip("/")):
        try:
            return z.read(cand)
        except KeyError:
            pass
    return None


def main():
    from PIL import Image
    z = zipfile.ZipFile(ZIP)
    ann = json.loads(z.read("data/annotations.json").decode("utf-8"))
    print("[ann] imgs =", len(ann["imgs"]))

    for split in ("train", "val", "test"):
        (OUT / "images" / split).mkdir(parents=True, exist_ok=True)
        (OUT / "labels" / split).mkdir(parents=True, exist_ok=True)

    calib, n_img, n_box, per = [], 0, 0, [0] * len(PL)

    for img_id, info in ann["imgs"].items():
        p = info["path"]
        boxes = [o for o in info.get("objects", []) if o["category"] in CLS]
        if not boxes:
            continue
        raw = zip_read(z, p)
        if raw is None:
            continue
        split = "train" if "train" in p else ("test" if "test" in p else "val")
        name = Path(p).name
        (OUT / "images" / split / name).write_bytes(raw)
        try:
            with Image.open(io.BytesIO(raw)) as im:
                W, H = im.size
        except Exception:
            continue
        lines = []
        for o in boxes:
            b = o["bbox"]
            x1, y1, x2, y2 = b["xmin"], b["ymin"], b["xmax"], b["ymax"]
            xc = min(max(((x1 + x2) / 2) / W, 0), 1)
            yc = min(max(((y1 + y2) / 2) / H, 0), 1)
            w = min(max((x2 - x1) / W, 0), 1)
            h = min(max((y2 - y1) / H, 0), 1)
            ci = CLS[o["category"]]
            lines.append("%d %.6f %.6f %.6f %.6f" % (ci, xc, yc, w, h))
            per[ci] += 1
        (OUT / "labels" / split / (Path(p).stem + ".txt")).write_text("\n".join(lines) + "\n")
        n_img += 1
        n_box += len(boxes)
        if len(calib) < CALIB_N:
            calib.append(str((OUT / "images" / split / name).resolve()))

    (OUT / "tt100k_pl.yaml").write_text(
        "path: %s\ntrain: images/train\nval: images/val\ntest: images/test\nnc: %d\nnames:\n%s\n"
        % (OUT.resolve(), len(PL),
           "\n".join("  %d: %s" % (i, n) for i, n in enumerate(PL))))
    (OUT / "sign_calib.txt").write_text("\n".join(calib) + "\n")

    print("[done] images=%d boxes=%d calib=%d" % (n_img, n_box, len(calib)))
    print("[per-class]", {PL[i]: per[i] for i in range(len(PL))})
    print("[yaml]", OUT / "tt100k_pl.yaml")


if __name__ == "__main__":
    main()
