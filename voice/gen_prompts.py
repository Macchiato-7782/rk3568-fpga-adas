# -*- coding: utf-8 -*-
"""
gen_prompts.py : 批量生成女声(晓晓)播报词条
用法: python gen_prompts.py
输出: voice_pkg/prompts/*.wav + prompts.json (24kHz mono s16le)
"""
import asyncio
import json
import subprocess
import sys
from pathlib import Path

import edge_tts
import imageio_ffmpeg

VOICE = "zh-CN-XiaoxiaoNeural"
BASE = Path(__file__).resolve().parent      # voice_pkg
OUT = BASE / "prompts"
FFMPEG = imageio_ffmpeg.get_ffmpeg_exe()


def build_catalog():
    c = {}
    # ---- 交互 ----
    c["WK_ACK"] = "我在"
    c["CHAT_HELLO"] = "你好，我是小紫"
    c["CHAT_NAME"] = "我是紫光号的车机，你可以叫我小紫"
    c["CHAT_INTRO"] = "我能播报预警、查询车况、控制演示"
    c["CHAT_BYE"] = "再见，一路平安"
    c["TIMEOUT"] = "我没听清，请再说一次"
    c["BOOT"] = "语音预警系统已启动"
    c["BOOT_READY"] = "系统正常，语音播报就绪"
    # ---- 视图/场景 ----
    c["VIEW_M1"] = "四路采集与图像处理"
    c["VIEW_M2"] = "静态演示"
    c["VIEW_M3"] = "小车动态演示"
    c["TUNNEL_IN"] = "正在进入隧道，光线增强已启用"
    c["TUNNEL_OUT"] = "正在驶离隧道"
    c["NIGHT"] = "夜间，光线增强已启用"
    c["FOG"] = "视野不佳，视觉增强已启用"
    # ---- 红绿灯 ----
    c["TL_RED"] = "前方红灯"
    c["TL_GREEN"] = "前方绿灯"
    c["RED_RUN"] = "前方红灯，请立即停车"
    # ---- 限速 ----
    for v in range(20, 121, 10):
        c[f"LIMIT_{v}"] = f"前方限速{v}"
        c[f"QA_LIMIT_{v}"] = f"当前限速{v}"
    # ---- 道路 ----
    c["ZEBRA"] = "前方斑马线，请慢行"
    c["STOP_SIGN"] = "前方停车标志，请慢行"
    # ---- 危险 ----
    c["PED_C"] = "前方行人危险"
    c["PED_L"] = "左前方行人危险"
    c["PED_R"] = "右前方行人危险"
    c["FCW_URGENT"] = "前车危险"
    c["CAR_NEAR_C"] = "前方车辆过近，请保持车距"
    c["CAR_NEAR_L"] = "左前方车辆过近，请保持车距"
    c["CAR_NEAR_R"] = "右前方车辆过近，请保持车距"
    c["SIDE_L"] = "左侧有车，禁止变道"
    c["SIDE_R"] = "右侧有车，禁止变道"
    c["OBS_C"] = "前方障碍物，请注意"
    c["OBS_L"] = "左前方障碍物，请注意"
    c["OBS_R"] = "右前方障碍物，请注意"
    c["SOLID"] = "实线变道危险，请保持车道"
    # ---- 变道 ----
    c["LANE_L"] = "正在向左变道"
    c["LANE_R"] = "正在向右变道"
    # ---- 路口转向 (与变道词条区分; 决策帧 state=14/15) ----
    c["JUNC_L"] = "路口左转"
    c["JUNC_R"] = "路口右转"
    c["JUNC_S"] = "路口直行"
    # ---- 超速 ----
    for v in range(1, 151):
        c[f"SPEED_{v}"] = f"当前时速{v}"
    c["OVER"] = "您已超速，请减速"
    # ---- 问答 ----
    c["QA_TL_RED"] = "现在红灯"
    c["QA_TL_GREEN"] = "现在绿灯"
    c["QA_TL_UNKNOWN"] = "现在看不清信号灯"
    c["QA_LANE_1"] = "现在在左侧车道"
    c["QA_LANE_2"] = "现在在中间车道"
    c["QA_LANE_3"] = "现在在右侧车道"
    c["QA_NO_ALARM"] = "目前没有报警"
    c["QA_SAFE"] = "目前路况安全，请保持注意力"
    c["QA_NO_LIMIT"] = "目前没有识别到限速牌"
    c["QA_NOT_READY"] = "我还不知道，请稍等"
    # ---- 控制确认 ----
    c["ACK_MUTE"] = "已静音"
    c["ACK_UNMUTE"] = "已打开语音播报"
    c["ACK_VOL_UP"] = "音量已调大"
    c["ACK_VOL_DOWN"] = "音量已调小"
    c["ACK_VIEW"] = "已切换视图"
    c["ACK_DRIVE_ON"] = "智驾已启动"
    c["ACK_DRIVE_OFF"] = "智驾已停止"
    c["NZP_ON"] = "NZP已激活"
    c["NZP_OFF"] = "NZP已退出"
    c["ACK_OK"] = "好的"
    c["ENH_ON"] = "好的，自适应画面增强已启用"
    return c


async def synth_one(sem, pid, text, wav):
    mp3 = wav.with_suffix(".mp3")
    for attempt in range(4):
        try:
            async with sem:
                comm = edge_tts.Communicate(text, VOICE)
                await comm.save(str(mp3))
            subprocess.run(
                [FFMPEG, "-y", "-loglevel", "error", "-i", str(mp3),
                 "-ar", "24000", "-ac", "1", "-c:a", "pcm_s16le", str(wav)],
                check=True)
            mp3.unlink(missing_ok=True)
            return pid, True
        except Exception as e:
            if attempt == 3:
                print(f"FAIL {pid}: {e}")
                return pid, False
            await asyncio.sleep(1.5 * (attempt + 1))


async def main():
    OUT.mkdir(parents=True, exist_ok=True)
    cat = build_catalog()
    manifest = {pid: {"file": f"{pid}.wav", "text": txt} for pid, txt in cat.items()}
    (OUT / "prompts.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    sem = asyncio.Semaphore(4)
    tasks = []
    for pid, txt in cat.items():
        wav = OUT / f"{pid}.wav"
        if wav.exists() and wav.stat().st_size > 1000:
            continue
        tasks.append(synth_one(sem, pid, txt, wav))
    print(f"catalog={len(cat)} pending={len(tasks)}")
    results = await asyncio.gather(*tasks)
    ok = sum(1 for _, r in results if r)
    print(f"done ok={ok} fail={len(results) - ok}")
    return 0 if ok == len(results) else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
