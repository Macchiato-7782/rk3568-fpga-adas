#!/bin/bash
# 一键启动语音服务: 跳过NPU预检(秒起), 等到 READY 再打印
# 想再试NPU: 删除 /userdata/voice/.probe_asr_rknn.json 后重启
cd /userdata/voice || exit 1
pkill -f voice_service.py 2>/dev/null
pkill -f "arecord -D plughw" 2>/dev/null
sleep 1
echo '{"ok": false}' > .probe_asr_rknn.json
rm -f voice.log
nohup bash run.sh >/dev/null 2>&1 &
for i in $(seq 1 60); do
    grep -q "READY" voice.log 2>/dev/null && break
    sleep 1
done
echo "=== voice.log ==="
tail -25 voice.log
echo
echo "=== 进程 ==="
pgrep -af voice_service.py || echo "(voice_service 未运行!)"
if grep -q "READY" voice.log 2>/dev/null; then
    echo "==> READY 就绪"
    echo "实时查看日志: tail -f /userdata/voice/voice.log"
    echo "前台带实时输出启动: bash /userdata/voice/run.sh"
else
    echo "==> 未就绪: 请把以上输出发给我"
fi
