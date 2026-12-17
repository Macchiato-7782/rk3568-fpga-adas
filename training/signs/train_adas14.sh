#!/usr/bin/env bash
#==============================================================================
# train_adas14.sh : 训练 14 类快模型 (限速牌11 + 锥桶 + 水马 + 斑马线) @640
#==============================================================================
set -e
DIR="$(cd "$(dirname "$0")" && pwd)"
export YOLO_CONFIG_DIR="$DIR/.yolo-config"
source "$DIR/.venv_train/bin/activate"
cd "$DIR"
yolo detect train model=yolo11n.pt data=adas14/adas14.yaml epochs=100 imgsz=640 batch=32 project="$DIR/runs" name=adas14
