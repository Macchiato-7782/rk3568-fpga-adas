#!/bin/bash
cd .
echo "== 街景截图 (最新 png) =="
ls -lt --time-style=long-iso *.png 2>/dev/null | head -3
echo "== 布置图照片 (6931*.jpg) =="
ls -l --time-style=long-iso 6931*.jpg 2>/dev/null | head -3
echo "== 黄昏视频帧 =="
ls -l --time-style=long-iso ./.tmp/vf/tl_040.0.png
echo "== 红绿灯素材目录 (36张对拍来源) =="
ls ./ADAS_红绿灯素材/ | head -8
ls ./ADAS_红绿灯素材/ | wc -l
echo "== 分辨率 =="
python3 - <<'EOF'
import glob, cv2
paths = [
    sorted(glob.glob('./*.png'))[-1],
    sorted(glob.glob('./6931*.jpg'))[-1],
    './.tmp/vf/tl_040.0.png',
]
for p in paths:
    img = cv2.imread(p)
    print(p, '->', None if img is None else img.shape)
EOF
