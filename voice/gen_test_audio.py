# -*- coding: utf-8 -*-
"""生成仿真用测试音频(16k mono wav): 唤醒词 + 命令词"""
import asyncio
import subprocess
from pathlib import Path

import edge_tts
import imageio_ffmpeg

BASE = Path(__file__).resolve().parent
OUT = BASE / "sim" / "audio"
FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()

ITEMS = {
    "wake_nihaoxiaozi_xiaoxiao": ("你好小紫", "zh-CN-XiaoxiaoNeural"),
    "wake_nihaoxiaozi_xiaoyi": ("你好小紫", "zh-CN-XiaoyiNeural"),
    "wake_haixiaozi_xiaoxiao": ("嗨小紫", "zh-CN-XiaoxiaoNeural"),
    "cmd_speed": ("现在车速多少", "zh-CN-XiaoxiaoNeural"),
    "cmd_tl": ("现在是什么灯", "zh-CN-XiaoxiaoNeural"),
    "cmd_limit": ("限速是多少", "zh-CN-XiaoxiaoNeural"),
    "cmd_lane": ("现在在哪个车道", "zh-CN-XiaoxiaoNeural"),
    "cmd_mute": ("静音", "zh-CN-XiaoxiaoNeural"),
    "cmd_unmute": ("打开语音播报", "zh-CN-XiaoxiaoNeural"),
    "cmd_view": ("切换视图", "zh-CN-XiaoxiaoNeural"),
    "cmd_left": ("左转", "zh-CN-XiaoxiaoNeural"),
    "cmd_stop": ("停车", "zh-CN-XiaoxiaoNeural"),
    "cmd_intro": ("你会什么", "zh-CN-XiaoxiaoNeural"),
}


async def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, (text, voice) in ITEMS.items():
        wav = OUT / f"{name}.wav"
        mp3 = OUT / f"{name}.mp3"
        if wav.exists():
            continue
        comm = edge_tts.Communicate(text, voice)
        await comm.save(str(mp3))
        subprocess.run([FFMPEG, "-y", "-loglevel", "error", "-i", str(mp3),
                        "-ar", "16000", "-ac", "1", "-c:a", "pcm_s16le", str(wav)],
                       check=True)
        mp3.unlink(missing_ok=True)
        print("ok", name)
    print("total", len(list(OUT.glob('*.wav'))))


asyncio.run(main())
