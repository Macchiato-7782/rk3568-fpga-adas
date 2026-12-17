# -*- coding: utf-8 -*-
"""
sim_models.py : 模型级仿真 (在 WSL/Linux 运行)
1) KWS: 官方 test_wavs + test_keywords.txt  -> 验证 KWS 集成
2) KWS: 我们的 keywords.txt + TTS 唤醒音     -> 验证唤醒词
3) ASR: 官方 test_wavs + TTS 命令音          -> 验证识别
用法: python3 sim_models.py
"""
import wave
from pathlib import Path

import numpy as np
import sherpa_onnx

ROOT = Path(".")
KWS = ROOT / "models/sherpa-onnx-kws-zipformer-wenetspeech-3.3M-2024-01-01"
ASR = ROOT / "models/sherpa-onnx-streaming-zipformer-small-bilingual-zh-en-2023-02-16"
SIM_AUDIO = ROOT / "code/sim/audio"
OUR_KEYWORDS = ROOT / "code/keywords.txt"

KWS_ENC = "encoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx"
KWS_DEC = "decoder-epoch-12-avg-2-chunk-16-left-64.int8.onnx"
KWS_JOI = "joiner-epoch-12-avg-2-chunk-16-left-64.int8.onnx"
ASR_ENC = "encoder-epoch-99-avg-1.int8.onnx"
ASR_DEC = "decoder-epoch-99-avg-1.int8.onnx"
ASR_JOI = "joiner-epoch-99-avg-1.int8.onnx"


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


def kws_spot(keywords_file, wavs, threshold=0.25, score=1.0):
    kws = sherpa_onnx.KeywordSpotter(
        tokens=str(KWS / "tokens.txt"),
        encoder=str(KWS / KWS_ENC), decoder=str(KWS / KWS_DEC),
        joiner=str(KWS / KWS_JOI), num_threads=1,
        keywords_file=str(keywords_file), keywords_score=score,
        keywords_threshold=threshold, provider="cpu")
    out = []
    for w in wavs:
        s = kws.create_stream()
        x = read16k(w)
        hit = ""
        for i in range(0, len(x), 1600):
            s.accept_waveform(16000, x[i:i + 1600])
            while kws.is_ready(s):
                kws.decode_stream(s)
            r = kws.get_result(s)
            if r:
                hit = r
                kws.reset_stream(s)
        out.append((Path(w).name, hit))
    return out


def asr_decode(wavs):
    rec = sherpa_onnx.OnlineRecognizer.from_transducer(
        tokens=str(ASR / "tokens.txt"),
        encoder=str(ASR / ASR_ENC), decoder=str(ASR / ASR_DEC),
        joiner=str(ASR / ASR_JOI), num_threads=2, sample_rate=16000,
        feature_dim=80, decoding_method="greedy_search",
        enable_endpoint_detection=False, provider="cpu")
    out = []
    for w in wavs:
        s = rec.create_stream()
        s.accept_waveform(16000, read16k(w))
        s.accept_waveform(16000, np.zeros(16000, dtype=np.float32))
        while rec.is_ready(s):
            rec.decode_stream(s)
        out.append((Path(w).name, rec.get_result(s)))
    return out


def main():
    print("=" * 20, "KWS-1: model test_wavs + test_keywords")
    test_wavs = sorted((KWS / "test_wavs").glob("*.wav"))
    for n, r in kws_spot(KWS / "test_wavs/test_keywords.txt", test_wavs):
        print(f"  {n:12s} -> {r if r else '-'}")

    print("=" * 20, "KWS-2: our keywords + TTS wake wavs")
    wake_wavs = sorted(SIM_AUDIO.glob("wake_*.wav"))
    hits = []
    for th in (0.25, 0.1, 0.05):
        hits = kws_spot(OUR_KEYWORDS, wake_wavs, threshold=th)
        print(f"  [threshold={th}]")
        for n, r in hits:
            print(f"    {n:34s} -> {r if r else '-'}")
        if all(r for _, r in hits):
            break

    print("=" * 20, "ASR-1: model test_wavs")
    for n, r in asr_decode(sorted((ASR / "test_wavs").glob("*.wav"))[:5]):
        print(f"  {n:12s} -> {r}")

    print("=" * 20, "ASR-2: TTS command wavs")
    for n, r in asr_decode(sorted(SIM_AUDIO.glob("cmd_*.wav"))):
        print(f"  {n:16s} -> {r}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
