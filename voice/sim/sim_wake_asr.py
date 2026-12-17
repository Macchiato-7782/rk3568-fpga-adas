# -*- coding: utf-8 -*-
"""WSL: 真实 ASR 走一遍唤醒词音频, 验证 ASR+本地鲁棒匹配唤醒"""
import sys
import wave
from pathlib import Path

import numpy as np
import sherpa_onnx

sys.path.insert(0, ".")
from textmatch import detect_wake  # noqa

ROOT = Path(".")
ASR = ROOT / "models/sherpa-onnx-streaming-zipformer-small-bilingual-zh-en-2023-02-16"
AUDIO = ROOT / "code/sim/audio"
WORDS = ["你好小紫", "嗨小紫", "你好小", "嗨小", "小紫"]
THR = 0.75


def read16k(path):
    with wave.open(str(path), "rb") as w:
        sr, n = w.getframerate(), w.getnchannels()
        raw = w.readframes(w.getnframes())
    x = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    if n > 1:
        x = x.reshape(-1, n).mean(axis=1)
    if sr != 16000:
        t = np.arange(len(x), dtype=np.float32) / sr
        t2 = np.arange(0, len(x) / sr, 1.0 / 16000, dtype=np.float32)
        x = np.interp(t2, t, x).astype(np.float32)
    return x


rec = sherpa_onnx.OnlineRecognizer.from_transducer(
    tokens=str(ASR / "tokens.txt"),
    encoder=str(ASR / "encoder-epoch-99-avg-1.int8.onnx"),
    decoder=str(ASR / "decoder-epoch-99-avg-1.int8.onnx"),
    joiner=str(ASR / "joiner-epoch-99-avg-1.int8.onnx"),
    num_threads=2, sample_rate=16000, feature_dim=80,
    decoding_method="greedy_search", enable_endpoint_detection=False,
    provider="cpu")


def transcribe(path):
    s = rec.create_stream()
    x = read16k(path)
    for i in range(0, len(x), 1600):
        s.accept_waveform(16000, x[i:i + 1600])
        while rec.is_ready(s):
            rec.decode_stream(s)
    s.accept_waveform(16000, np.zeros(16000, dtype=np.float32))
    while rec.is_ready(s):
        rec.decode_stream(s)
    return rec.get_result(s)


ok = True
for wav in sorted(AUDIO.glob("wake_*.wav")):
    text = transcribe(wav)
    score, word = detect_wake(text, WORDS, THR)
    hit = bool(word)
    print(f"{wav.name:34s} text={text!r:24s} -> {word or '-'} ({score:.2f})")
    if not hit:
        ok = False
for wav in sorted(AUDIO.glob("cmd_*.wav"))[:5]:
    text = transcribe(wav)
    score, word = detect_wake(text, WORDS, THR)
    print(f"{wav.name:34s} text={text!r:24s} -> {word or '-'} ({score:.2f})")
    if word:
        ok = False

print("WAKE-ASR TEST", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
