#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
pt="$(realpath "$1")"
export YOLO_CONFIG_DIR="$root/.yolo-config"
export PYTHONPATH="$root/ultralytics_yolo11"
"$root/.venv_train/bin/python" - "$pt" "${2:-640}" <<'PY'
import sys
from pathlib import Path
from ultralytics import YOLO
if Path(sys.argv[1]).with_suffix('.onnx').exists():
    sys.exit('Use a fresh directory to avoid overwriting existing ONNX files.')
YOLO(sys.argv[1]).export(format='rknn', imgsz=int(sys.argv[2]), opset=12)
PY
