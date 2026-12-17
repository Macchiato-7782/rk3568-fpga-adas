# 小紫 · 本地语音服务

[指令词表](指令词表.md) · [预警与调度](../docs/design/02_智能语音播报.md) · [事件入口](../rk3568/ADAS_sw_test/voice_tap.cpp)

默认由 CPU 关键词检测唤醒，RK3568 运行流式 ASR，失败时退回 CPU。Paraformer 用于离线复核。语音服务从 `/tmp/veh_voice.sock` 接收车机事件，通过本地播放器播出 [232 条预生成提示](prompts/prompts.json)。车况问答和控制指令由 [textmatch.py](textmatch.py) 匹配。

### 准备

在仓库根目录执行 `python3 tools/fetch.py voice`。若需要 Paraformer 一并安装，改用 `python3 tools/fetch.py offline`。下载器按 [配置](config.json) 筛选并校验文件，离线下载包保存在 `.cache`。执行 `python3 tools/fetch.py sdk` 为车机和语音准备板端库。

把本目录复制到板上 `/userdata/voice`，并按 [板端指南](../docs/BUILD.md) 部署 RK 主程序。准备 Python 3.10 AArch64、alsa-utils、xdotool 和 socat。以下命令在板端独立 Python 环境执行。

```bash
cd /userdata/voice
python3 -m pip install numpy==2.2.6 pypinyin==0.55.0 sherpa-onnx==1.13.8
RKNN_RT=/userdata/ADAS_sw_test/lib/librknnrt.so bash install.sh
bash mic_check.sh
bash selftest.sh
VOICE_PY="$(command -v python3)" bash run.sh
```

服务运行后说“你好小紫”，听到“我在”再问“现在是什么灯”。另一终端可运行 `python3 /userdata/voice/inject_demo.py` 注入演示事件。无声时先查 `arecord -l` 和 `aplay -l`，再调整 [config.json](config.json) 中的设备与音量。启动脚本会停止已有的同名语音进程，请勿在录音过程中运行。

- 纯文本回归用 `python3 sim/test_match.py`。模型自检使用合成唤醒音和命令音，检测到非空转写不代表逐字正确。
- 提示音由 [生成脚本](gen_prompts.py) 使用 Microsoft 晓晓音色制作。正常运行不需要联网生成语音，重生成前请备份原词库。背景音乐不附带，可自行提供有使用权的 `audio/music.wav`。
- [副屏轮播](../rk3568/display/) 为独立程序，部署路径是 `/userdata/display`。
