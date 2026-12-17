#!/bin/bash
# 板端自检: 依赖/声卡/模型/喇叭/事件注入闭环
cd /userdata/voice
export LD_LIBRARY_PATH="/userdata/voice/lib:${LD_LIBRARY_PATH}"
PY="env LD_PRELOAD=/userdata/voice/lib/librknnrt.so python3"
PLAYDEV=$(aplay -l 2>/dev/null | awk '/es8388/{c=$2;sub(":","",c);print "plughw:"c",0";exit}')
[ -z "$PLAYDEV" ] && PLAYDEV=plughw:0,0
echo "== [1] Python 依赖"
$PY -c "import sys, sherpa_onnx, numpy, pypinyin; print('  py', sys.version.split()[0], '| sherpa', sherpa_onnx.__version__, '| numpy', numpy.__version__, '| pypinyin', pypinyin.__version__)"
echo "== [2] 声卡"
aplay -l 2>/dev/null | head -8
arecord -l 2>/dev/null | head -6
echo "== [3] 模型自检 (KWS=CPU / ASR=rknn, 失败自动降级)"
$PY selftest.py
echo "== [4] 喇叭测试: 应听到「我在」"
aplay -D "$PLAYDEV" -q prompts/WK_ACK.wav && echo "  播放完成 (无声请查功放/音量)"
echo "== [5] 事件注入闭环 (自动起服务->注入->停止)"
rm -f /tmp/vt_selftest.log
$PY voice_service.py --config config.json --duration 90 > /tmp/vt_selftest.log 2>&1 &
SV=$!
for i in $(seq 1 300); do grep -q "READY" /tmp/vt_selftest.log && break; sleep 0.5; done
sleep 1
python3 inject_demo.py
for i in $(seq 1 45); do grep -q "\[PLAY\] SIDE_L" /tmp/vt_selftest.log && break; sleep 1; done
kill $SV 2>/dev/null
wait $SV 2>/dev/null
echo "-- 播报记录:"
grep "\[PLAY\]" /tmp/vt_selftest.log || { echo "  (无播报, 日志尾部:)"; tail -8 /tmp/vt_selftest.log; }
