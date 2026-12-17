#!/bin/bash
# 启动语音服务 (前台运行: 日志实时显示并写入 voice.log; Ctrl+C 退出)
# 后台启动用: bash start_fast.sh
cd /userdata/voice
pkill -f voice_service.py 2>/dev/null      # 防重复实例
pkill -f "arecord -D plughw" 2>/dev/null   # 清理残留采集(否则设备busy)
sleep 1
export DISPLAY="${DISPLAY:-:0}"

# python 解释器: 桌面图标(GUI)环境无 conda PATH, 这里自动定位 py310
# 逐个候选验证 "能 import numpy+sherpa_onnx" 才采用, 防止落到系统 python
PY="${VOICE_PY:-}"
if [ -z "$PY" ]; then
    for c in "$HOME/.local/share/mamba/envs/py310/bin/python3" \
             /root/.local/share/mamba/envs/py310/bin/python3 \
             /root/miniconda3/envs/py310/bin/python3 \
             /opt/conda/envs/py310/bin/python3 \
             /root/anaconda3/envs/py310/bin/python3 \
             /home/linaro/miniconda3/envs/py310/bin/python3 \
             /home/linaro/anaconda3/envs/py310/bin/python3; do
        if [ -x "$c" ] && "$c" -c "import numpy, sherpa_onnx" >/dev/null 2>&1; then
            PY="$c"
            break
        fi
    done
fi
[ -n "$PY" ] || PY=$(command -v python3)
echo "python: $PY" >> voice.log

env LD_PRELOAD="/userdata/voice/lib/librknnrt.so" \
    LD_LIBRARY_PATH="/userdata/voice/lib:${LD_LIBRARY_PATH}" \
    nice -n -5 "$PY" -u voice_service.py --config config.json 2>&1 | tee -a voice.log
