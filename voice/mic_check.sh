#!/bin/bash
# mic_check.sh : 录制10秒并回放 (最简单)
# 用法: bash mic_check.sh [秒数, 默认10]
cd /userdata/voice || exit 1
D=${1:-10}

MIC=$(arecord -l 2>/dev/null | grep -i usb | head -1 | sed -n 's/card \([0-9]*\):.*/\1/p'); MIC=${MIC:-0}
SPK=$(aplay -l 2>/dev/null | grep -i es8388 | head -1 | sed -n 's/card \([0-9]*\):.*/\1/p'); SPK=${SPK:-1}

echo "== 录制 ${D}s (麦克风 card $MIC): 请说话 =="
REC=""
for R in 48000 24000 16000; do
    if arecord -D plughw:$MIC,0 -f S16_LE -r $R -c 1 -d "$D" /tmp/mic_check.wav 2>/dev/null; then
        REC=$R
        echo "  录制完成 (${R}Hz)"
        break
    fi
done
[ -n "$REC" ] || { echo "录音失败!"; exit 1; }

amixer -c $SPK sset PCM 60% >/dev/null 2>&1    # 确保播放音量(与服务一致)

echo "== 回放 (喇叭 card $SPK) =="
if aplay -D plughw:$SPK,0 -q /tmp/mic_check.wav 2>/dev/null; then
    echo "== 完成 =="
    exit 0
fi

echo "  直放不支持, 转 24k 再放..."
PY=""
for c in "$HOME/.local/share/mamba/envs/py310/bin/python3" \
         /root/.local/share/mamba/envs/py310/bin/python3 \
         /root/miniconda3/envs/py310/bin/python3 \
         /opt/conda/envs/py310/bin/python3; do
    [ -x "$c" ] && { PY="$c"; break; }
done
[ -n "$PY" ] || PY=$(command -v python3)
"$PY" - <<'PY'
import wave
from math import gcd

import numpy as np

src, dst = "/tmp/mic_check.wav", "/tmp/mic_check_play.wav"
with wave.open(src, "rb") as w:
    sr = w.getframerate()
    x = np.frombuffer(w.readframes(w.getnframes()), dtype=np.int16).astype(np.float32)
if sr != 24000:
    g = gcd(24000, sr)
    up, down = 24000 // g, sr // g
    y = np.zeros(len(x) * up, dtype=np.float32)
    y[::up] = x
    ntaps = 64 * up
    t = np.arange(ntaps) - (ntaps - 1) / 2.0
    fc = 0.5 / max(up, down)
    h = (np.sinc(2 * fc * t) * np.hamming(ntaps)).astype(np.float32)
    h /= h.sum()
    x = np.convolve(y, h, mode="same")[::down]
x = np.clip(x, -32768, 32767).astype(np.int16)
with wave.open(dst, "wb") as w:
    w.setnchannels(1)
    w.setsampwidth(2)
    w.setframerate(24000)
    w.writeframes(x.tobytes())
print("  已转 24k")
PY
aplay -D plughw:$SPK,0 -q /tmp/mic_check_play.wav && echo "== 完成 ==" || echo "== 回放失败! =="
