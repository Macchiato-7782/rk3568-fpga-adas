# -*- coding: utf-8 -*-
"""鲁棒匹配单元测试: 直接引用 voice_service.Intent 的规则(防两处不一致)"""
import sys
from pathlib import Path

CODE = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(CODE))
from voice_service import Intent  # noqa
from textmatch import sim  # noqa

INTENT = Intent({"match": {"threshold": 0.72}})


def match(text):
    return INTENT.match(text)


POS = [
    # 车况问答
    ("现在车多少", "qa_speed"),
    ("现在车速多少", "qa_speed"),
    ("现在跑多快", "qa_speed"),
    ("限速是多少", "qa_limit"),
    ("现在限速多少", "qa_limit"),
    ("现在是什么灯", "qa_tl"),
    ("红绿灯是什么颜色", "qa_tl"),
    ("前面是红灯吗", "qa_tl"),
    ("现在在哪个车道", "qa_lane"),
    ("前方有什么", "qa_ahead"),
    ("前面路况怎么样", "qa_ahead"),
    ("现在安全吗", "qa_safe"),
    # 播报控制(含预警开关)
    ("打开语音邑AL", "ctl_unmute"),      # ASR 噪声样例
    ("打开语音播报", "ctl_unmute"),
    ("打开预警", "ctl_unmute"),
    ("关闭预警", "ctl_mute"),
    ("静茉", "ctl_mute"),                # 同音: 静默
    ("静音", "ctl_mute"),
    ("大声点", "ctl_vol_up"),
    ("音量调低", "ctl_vol_down"),        # 板端实测句
    ("量调低", "ctl_vol_down"),          # 句首截断样例
    ("提高音量", "ctl_vol_up"),
    # 视图/驾驶控制
    ("切换", "ctl_view"),
    ("切换视图", "ctl_view"),
    ("启动智驾", "ctl_drive_on"),
    ("开启智驾", "ctl_drive_on"),
    ("打开支架", "ctl_drive_on"),        # 板端实测: "打开智驾"被误识别
    ("开自架", "ctl_drive_on"),          # 板端实测: "开启智驾"被误识别
    ("智能驾驶", "ctl_drive_on"),        # 板端实测: 识别正确但原词表缺
    ("退出智驾", "ctl_drive_off"),
    ("关闭智驾", "ctl_drive_off"),
    ("族自驾", "ctl_drive_off"),         # 板端实测: "退出智驾"被误识别
    ("启动图像处理", "ctl_enh_on"),
    ("图像处理", "ctl_enh_on"),
    ("往左拐", "ctl_left"),
    ("左转", "ctl_left"),
    ("左边到", "ctl_left"),              # 板端实测样例
    ("帮我停车", "ctl_stop"),
    ("重置一下", "ctl_reset"),
    ("提速", "ctl_accel"),
    ("变道二", "ctl_lane2"),
    # 音乐
    ("放首歌", "ctl_music"),
    ("来点音乐", "ctl_music"),
    ("停止音乐", "ctl_music_stop"),
    # 闲聊
    ("你会什么", "chat_intro"),
    ("你叫什么", "chat_name"),
    ("你是谁", "chat_name"),
    ("再见", "chat_bye"),
]

NEG = [
    "这个景点不错",
    "今天天气怎么样",
    "打开车窗",
    "关闭车窗",
    "帮我订一张票",
    "前面路口有家餐厅",
]

ok = True


def check(name, got, want):
    global ok
    if got != want:
        print(f"FAIL {name}: got={got} want={want}")
        ok = False


for text, want in POS:
    check(f"POS[{text}]", match(text), want)
for text in NEG:
    got = match(text)
    if got is not None:
        print(f"FAIL NEG[{text}] -> {got}")
        ok = False

for a, b, lo in (("你好小紫", "你好小梓", 0.9),
                 ("你好小紫", "你好小子", 0.85),
                 ("你好小紫", "今天天气", 0.0)):
    s = sim(a, b)
    if not (s >= lo if lo else s < 0.5):
        print(f"FAIL sim('{a}','{b}') = {s:.2f}")
        ok = False

print("MATCH TEST", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
