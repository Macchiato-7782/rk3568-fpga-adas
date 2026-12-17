#!/usr/bin/env bash
set -euo pipefail
python3 - "$@" <<'PY'
from pathlib import Path
import sys
from rknn.api import RKNN

if len(sys.argv) != 4:
    sys.exit("Usage: bash convert_rknn.sh INPUT.onnx CALIB.txt OUTPUT.rknn")
model, dataset, out = map(Path, sys.argv[1:])
files = [Path(s.strip()) for s in dataset.read_text().splitlines() if s.strip()]
if not files or not all(p.is_file() for p in files):
    sys.exit("Calibration list empty or image missing")
if out.exists():
    sys.exit(f"Choose another output path: {out}")
r = RKNN()
try:
    for fn, args in [(r.config, dict(mean_values=[[0,0,0]], std_values=[[255,255,255]], target_platform='rk3568')),
                     (r.load_onnx, dict(model=str(model.resolve()))),
                     (r.build, dict(do_quantization=True, dataset=str(dataset.resolve()))),
                     (lambda: r.export_rknn(str(out)), {})]:
        code = fn(**args)
        if code != 0:
            sys.exit(f"{fn.__name__} failed: {code}")
finally:
    r.release()
PY
