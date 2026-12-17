# -*- coding: utf-8 -*-
"""唤醒词鲁棒匹配测试 (纯文本; 拼音+声母模糊)"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from textmatch import detect_wake  # noqa

WORDS = ["你好小紫", "嗨小紫", "你好小", "嗨小", "小紫"]
THR = 0.75

POS = [
    "你好小紫", "你好小梓", "你好小指", "你好小子", "你好 小紫",
    "嗯你好小紫", "你好小紫呀", "嗨小紫", "海小紫",
    "你好棋子", "你好小猪", "嗨棋子",
    "小紫", "小子", "小纸",
    "你好小", "嗨小", "你好小棋", "嗨小紫啊",
]
NEG = [
    "你好", "你好吗", "嗨", "今天天气不错", "紫气东来",
    "你好请问洗手间在哪里", "小朋友你好", "嗨起来", "海豚音",
    "孩子", "椅子",
]

ok = True
for t in POS:
    s, w = detect_wake(t, WORDS, THR)
    if not w:
        print(f"FAIL POS[{t}] not detected")
        ok = False
for t in NEG:
    s, w = detect_wake(t, WORDS, THR)
    if w:
        print(f"FAIL NEG[{t}] -> {w} ({s:.2f})")
        ok = False

print("WAKE TEST", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
