# -*- coding: utf-8 -*-
"""板端模型自检: KWS(默认CPU, 轻量) + ASR(默认rknn, 失败自动降级CPU)"""
import json
import sys
import wave
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
CFG = json.loads((ROOT / "config.json").read_text(encoding="utf-8-sig"))

sys.path.insert(0, str(ROOT))
from voice_service import build_engine  # noqa: E402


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


def kws_check(eng):
    """用真实唤醒配置: 我们的 keywords.txt + audio_samples 唤醒音"""
    kws = eng.kws
    for name in ("wake_nihaoxiaozi_xiaoxiao.wav", "wake_haixiaozi_xiaoxiao.wav"):
        sample = ROOT / "audio_samples" / name
        if not sample.exists():
            continue
        x = read16k(sample)
        s = kws.create_stream()
        got = ""
        for i in range(0, len(x), 1600):
            s.accept_waveform(16000, x[i:i + 1600])
            while kws.is_ready(s):
                kws.decode_stream(s)
            r = kws.get_result(s)
            if r:
                got = r
                kws.reset_stream(s)
        print(f"  KWS {name} -> {got if got else '-'}")
        if got:
            return 1
    return 0


def asr_check(eng):
    m = dict(CFG["asr"])
    d = ROOT / m["dir"]
    rec = eng.rec
    wavs = sorted((ROOT / "audio_samples").glob("cmd_*.wav"))
    texts = []
    for w in wavs:
        s = rec.create_stream()
        x = read16k(w)
        s.accept_waveform(16000, x)
        s.accept_waveform(16000, np.zeros(16000, dtype=np.float32))
        while rec.is_ready(s):
            rec.decode_stream(s)
        t = rec.get_result(s)
        print(f"  ASR {w.name} -> {t}")
        texts.append(t)
    return texts


def main():
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except Exception:
        pass
    print("[selftest] kws=%s asr=%s" %
          (CFG["kws"].get("provider"), CFG["asr"].get("provider")))
    hits = 0
    try:
        k = build_engine(CFG, ROOT, "kws", str(ROOT / "config.json"))
        hits = kws_check(k)
        print("  KWS:", "PASS" if hits >= 1 else "FAIL(no hit)")
    except Exception as e:
        print("  KWS FAIL:", e)
    ok_asr = False
    try:
        a = build_engine(CFG, ROOT, "asr", str(ROOT / "config.json"))
        texts = asr_check(a)
        ok_asr = any(texts)
        print("  ASR:", "PASS" if ok_asr else "FAIL(empty)")
    except Exception as e:
        print("  ASR FAIL:", e)
    ok_asr = ok_asr and hits >= 1
    print("[selftest]", "PASS" if ok_asr else "FAIL")
    return 0 if ok_asr else 1


if __name__ == "__main__":
    sys.exit(main())
