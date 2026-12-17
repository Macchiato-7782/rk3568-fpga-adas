#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
voice_service.py : RK3568 离线语音预警/问答服务 (智能车机)
- 唤醒: KWS(你好小紫 / 嗨小紫)  识别: 流式ASR   回复: 预录女声 WAV
- 事件: voice_tap 旁路 hook -> /tmp/veh_voice.sock (JSON行)
- 交互: 唤醒->"我在"->听(端点:文本600ms不增长/尾静音700ms/6s兜底)->规则意图->播报
- 仿真: --events-jsonl / --sim-wav, 无麦克风和喇叭也能验证
"""
import argparse
import json
import logging
import os
import queue
import re
import shlex
import signal
import socket
import subprocess
import sys
import threading
import time
import wave
from collections import deque
from pathlib import Path

import numpy as np

from textmatch import match_intent, detect_wake

try:
    import sherpa_onnx
except ImportError:          # --no-models 仿真不需要
    sherpa_onnx = None

SR = 16000
CHUNK_MS = 100
CHUNK = SR * CHUNK_MS // 1000

# ---- adas_state.h 枚举镜像 ----
(AL_NONE, AL_RED_LIGHT_RUN, AL_SOLID_LINE, AL_PED, AL_FCW,
 AL_SIDE, AL_OVERTAKE, AL_OBS) = range(8)
(S_INIT, S_DRIVE, S_DECEL, S_RED_STOP, S_SIGNAL_RUN, S_TURN_L, S_TURN_R,
 S_BLOCKED, S_SIDE_WARN, S_PED_BRAKE, S_FCW_BRAKE, S_STOP,
 S_STOP_SIGN, S_ZEBRA, S_JUNC_L, S_JUNC_R, S_JUNC_S) = range(17)
TL_UNKNOWN, TL_RED, TL_GREEN, TL_YELLOW = 0, 1, 2, 3
ZONE_C, ZONE_L, ZONE_R = 0, 1, 2

E = logging.getLogger("voice")


def now_ms():
    return time.monotonic() * 1000.0


def read_wav16k(path):
    with wave.open(str(path), "rb") as w:
        sr = w.getframerate()
        n = w.getnchannels()
        raw = w.readframes(w.getnframes())
    x = np.frombuffer(raw, dtype=np.int16).astype(np.float32) / 32768.0
    if n > 1:
        x = x.reshape(-1, n).mean(axis=1)
    if sr != SR:
        t = np.arange(len(x), dtype=np.float32) / sr
        t2 = np.arange(0, len(x) / sr, 1.0 / SR, dtype=np.float32)
        x = np.interp(t2, t, x).astype(np.float32)
    return x


class Prompts:
    def __init__(self, cfg, root, sim=False):
        self.sim = sim
        self.dir = (root / cfg["prompts"]["dir"]).resolve()
        meta = json.loads((self.dir / "prompts.json").read_text(encoding="utf-8"))
        self.meta = meta
        music = root / "audio" / "music.wav"
        if music.exists():
            meta.setdefault("MUSIC", {"file": str(music.resolve()), "text": "音乐"})
        self.play_cmd = cfg["audio"]["play_cmd"]
        self.dev = cfg["audio"]["playback_device"]
        if self.dev == "auto":
            self.dev = resolve_playback_device()
            E.info("playback device: %s", self.dev)
        self.played_log = None
        self._proc = None
        self._lock = threading.Lock()
        self._play_mutex = threading.Lock()
        self._log_lock = threading.Lock()
        self._interrupt = threading.Event()
        self.sim_music_secs = float(cfg.get("talk", {}).get("sim_music_secs", 0))
        self.music_pos_ms = 0
        self.music_rate = 0

    def exists(self, pid):
        return pid in self.meta and (self.dir / self.meta[pid]["file"]).exists()

    def _log_played(self, pid):
        if self.played_log is None:
            return
        with self._log_lock:
            with open(self.played_log, "a", encoding="utf-8") as f:
                f.write(pid + "\n")
                f.flush()

    def play(self, pid, volume=None):
        if not self.exists(pid):
            E.warning("prompt missing: %s", pid)
            return
        p = str(self.dir / self.meta[pid]["file"])
        if self.sim:
            self._log_played(pid)
            E.info("[PLAY] %s :: %s", pid, self.meta[pid]["text"])
            time.sleep(min(0.8, 0.02 * len(self.meta[pid]["text"])))
            return
        with self._play_mutex:
            E.info("[PLAY] %s :: %s", pid, self.meta[pid]["text"])
            cmd = self.play_cmd.format(dev=self.dev).split()
            with self._lock:
                self._kill_locked()
                self._proc = subprocess.Popen(cmd + [p],
                                              stdout=subprocess.DEVNULL,
                                              stderr=subprocess.DEVNULL)
                proc = self._proc
            proc.wait()
            with self._lock:
                if self._proc is proc:
                    self._proc = None

    def _kill_locked(self):
        if self._proc and self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=0.5)
            except Exception:
                self._proc.kill()
        self._proc = None

    def stop(self):
        self._interrupt.set()
        with self._lock:
            self._kill_locked()

    def play_music(self, seek_ms=0):
        """播放音乐(可中断可续播). 返回 'finished' | 'interrupted' | 'missing'"""
        if not self.exists("MUSIC"):
            return "missing"
        path = self.dir / self.meta["MUSIC"]["file"]
        pid = "MUSIC" if seek_ms <= 0 else "MUSIC_RESUME"
        if self.sim:
            self._interrupt.clear()
            self._log_played(pid)
            E.info("[PLAY] %s :: 音乐 (from %.1fs)", pid, seek_ms / 1000.0)
            t0 = time.time()
            while (time.time() - t0) < self.sim_music_secs and \
                    not self._interrupt.is_set():
                time.sleep(0.05)
            if self._interrupt.is_set():
                self.music_pos_ms = int(seek_ms + (time.time() - t0) * 1000)
                return "interrupted"
            self.music_pos_ms = 0
            return "finished"
        with wave.open(str(path), "rb") as w:
            ch = w.getnchannels()
            sw = w.getsampwidth()
            rate = w.getframerate()
            total = w.getnframes()
            self.music_rate = rate
            start = max(0, min(int(seek_ms * rate / 1000.0), max(0, total - 1)))
            w.setpos(start)
            frame_bytes = ch * sw
            fmt = {1: "U8", 2: "S16_LE", 4: "S32_LE"}.get(sw, "S16_LE")
            self._interrupt.clear()
            with self._play_mutex:
                cmd = self.play_cmd.format(dev=self.dev).split()
                cmd += ["-f", fmt, "-r", str(rate), "-c", str(ch),
                        "-t", "raw", "-"]
                with self._lock:
                    self._kill_locked()
                    self._proc = subprocess.Popen(
                        cmd, stdin=subprocess.PIPE,
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    proc = self._proc
                E.info("[PLAY] %s :: 音乐 (from %.1fs)", pid, start / rate)
                frames = 0
                interrupted = False
                try:
                    while True:
                        data = w.readframes(4096)
                        if not data:
                            break
                        proc.stdin.write(data)
                        frames += len(data) // frame_bytes
                except (BrokenPipeError, ValueError, OSError):
                    interrupted = True
                if not interrupted:
                    try:
                        proc.stdin.close()
                    except Exception:
                        pass
                    proc.wait()
                else:
                    with self._lock:
                        self._kill_locked()
                safety = int(0.3 * rate)          # 留 0.3s 重叠, 续播更自然
                self.music_pos_ms = max(
                    0, int((start + frames - safety) * 1000.0 / rate))
                finished = (not interrupted) and (start + frames >= total)
                failed = (interrupted and frames == 0
                          and proc.poll() is not None
                          and not self._interrupt.is_set())
                with self._lock:
                    if self._proc is proc:
                        self._proc = None
                if failed:
                    return "failed"
                return "finished" if finished else "interrupted"


class Kws:
    def __init__(self, cfg, root, override=None):
        if sherpa_onnx is None:
            raise RuntimeError("sherpa_onnx 未安装(请用 --no-models 或安装依赖)")
        m = dict(cfg["kws"])
        if override:
            m.update(override)
        d = (root / m["dir"]).resolve()
        self.keywords = (root / m["keywords_file"]).resolve()
        self.kws = sherpa_onnx.KeywordSpotter(
            tokens=str(d / "tokens.txt"),
            encoder=str(d / m["encoder"]),
            decoder=str(d / m["decoder"]),
            joiner=str(d / m["joiner"]),
            num_threads=int(m.get("num_threads", 1)),
            keywords_file=str(self.keywords),
            keywords_score=m.get("score", 1.0),
            keywords_threshold=m.get("threshold", 0.25),
            provider=m.get("provider", cfg["provider"]),
        )
        self.stream = self.kws.create_stream()

    def feed(self, samples):
        self.stream.accept_waveform(SR, samples)
        while self.kws.is_ready(self.stream):
            self.kws.decode_stream(self.stream)
        r = self.kws.get_result(self.stream)
        if r:
            self.kws.reset_stream(self.stream)
        return r


class Asr:
    def __init__(self, cfg, root, override=None):
        if sherpa_onnx is None:
            raise RuntimeError("sherpa_onnx 未安装(请用 --no-models 或安装依赖)")
        m = dict(cfg["asr"])
        if override:
            m.update(override)
        d = (root / m["dir"]).resolve()
        self.rec = sherpa_onnx.OnlineRecognizer.from_transducer(
            tokens=str(d / "tokens.txt"),
            encoder=str(d / m["encoder"]),
            decoder=str(d / m["decoder"]),
            joiner=str(d / m["joiner"]),
            num_threads=int(m.get("num_threads",
                                  1 if m.get("provider", cfg.get("provider")) == "rknn" else 2)),
            sample_rate=SR,
            feature_dim=80,
            decoding_method="greedy_search",
            enable_endpoint_detection=False,
            provider=m.get("provider", cfg["provider"]),
        )

    def new_stream(self):
        return self.rec.create_stream()

    def feed(self, stream, samples):
        stream.accept_waveform(SR, samples)
        while self.rec.is_ready(stream):
            self.rec.decode_stream(stream)
        return self.rec.get_result(stream).strip() if self.rec.get_result(stream) else ""

    def reset(self, stream):
        self.rec.reset(stream)


class OfflineAsr:
    """非流式 Paraformer: 命令窗最终解码(短命令准确率远高于流式小模型)"""

    def __init__(self, cfg, root):
        self.rec = None
        c = cfg.get("asr_offline") or {}
        if not c or sherpa_onnx is None:
            return
        d = (root / c["dir"]).resolve()
        model = d / c.get("model", "model.int8.onnx")
        tokens = d / c.get("tokens", "tokens.txt")
        if not (model.exists() and tokens.exists()):
            E.warning("offline ASR 模型缺失: %s (命令窗将退回流式结果)", d)
            return
        try:
            self.rec = sherpa_onnx.OfflineRecognizer.from_paraformer(
                paraformer=str(model), tokens=str(tokens),
                num_threads=int(c.get("num_threads", 2)), sample_rate=SR,
                feature_dim=80, decoding_method="greedy_search",
                provider="cpu")
            E.info("offline ASR (paraformer): %s", model.name)
        except Exception as ex:
            E.warning("offline ASR 初始化失败: %s", ex)

    def decode(self, x):
        if self.rec is None or x is None or len(x) < SR // 4:
            return ""
        s = self.rec.create_stream()
        s.accept_waveform(SR, np.asarray(x, dtype=np.float32))
        self.rec.decode_stream(s)
        return (s.result.text or "").strip()


def _cards_from(cmd):
    try:
        out = subprocess.check_output(cmd, text=True, stderr=subprocess.STDOUT)
    except Exception:
        return []
    return re.findall(r"card (\d+): (\S+)", out)


def resolve_playback_device():
    """auto: 按名字找 ES8388 声卡(插 USB 麦后卡号会变)"""
    for idx, name in _cards_from(["aplay", "-l"]):
        if "es8388" in name.lower():
            return f"plughw:{idx},0"
    return "plughw:0,0"


def resolve_playback_card():
    for idx, name in _cards_from(["aplay", "-l"]):
        if "es8388" in name.lower():
            return idx
    return "0"


def resolve_capture_card():
    """USB 麦卡号(插拔后卡号会变)"""
    for idx, name in _cards_from(["arecord", "-l"]):
        if "usb" in name.lower():
            return idx
    for idx, name in _cards_from(["arecord", "-l"]):
        n = name.lower()
        if "es8388" not in n and "hdmi" not in n and "rockchip" not in n:
            return idx
    return "0"


def resolve_capture_device():
    """auto: 优先非板载(USB)声卡, 否则 card0"""
    try:
        out = subprocess.check_output(["arecord", "-l"], text=True,
                                      stderr=subprocess.STDOUT)
    except Exception:
        return "default"
    cards = re.findall(r"card (\d+): (\S+)", out)
    for idx, name in cards:
        n = name.lower()
        if "usb" in n:
            return f"plughw:{idx},0"
    for idx, name in cards:
        n = name.lower()
        if "es8388" not in n and "hdmi" not in n and "rockchip" not in n:
            return f"plughw:{idx},0"          # 非板载卡(通常是 USB 麦)
    return f"plughw:{cards[0][0]},0" if cards else "default"


class AudioIn:
    """16k mono s16le 采集; sim 模式从 wav 循环读"""

    def __init__(self, cfg, sim_wav=None):
        self.q = queue.Queue(maxsize=30)   # ~3s; 处理滞后时丢最旧, 保持近实时
        self.stop_flag = False
        self.raw_cmd = cfg["audio"]["record_cmd"]
        self.dev = cfg["audio"].get("capture_device", "auto")
        self.sim_wav = sim_wav
        self._th = None
        self._proc = None
        self.drop = False            # True: 读取设备但不入队(播放期丢弃回声)
        self.gain = float(cfg["audio"].get("input_gain", 1.0))
        if not sim_wav:
            if self.dev == "auto":
                self.dev = resolve_capture_device()
            E.info("capture device: %s", self.dev)

    def drain(self):
        n = 0
        try:
            while True:
                self.q.get_nowait()
                n += 1
        except queue.Empty:
            pass
        return n

    def stop(self):
        self.stop_flag = True
        p = self._proc
        if p and p.poll() is None:
            try:
                p.terminate()
            except Exception:
                pass

    def start(self):
        self._th = threading.Thread(target=self._run, daemon=True)
        self._th.start()

    def _run(self):
        if self.sim_wav:
            x = read_wav16k(self.sim_wav)
            if self.gain != 1.0:
                x = np.clip(x * self.gain, -1.0, 1.0)
            pos = 0
            while not self.stop_flag:
                if pos + CHUNK > len(x):
                    pos = 0
                    self.q.put(None)  # 文件结束标记
                    time.sleep(0.2)
                    continue
                self.q.put(x[pos:pos + CHUNK].copy())
                pos += CHUNK
                time.sleep(CHUNK_MS / 1000.0)
            return
        dev = self.dev
        if dev == "auto":
            dev = resolve_capture_device()
        need = CHUNK * 2
        attempt = 0
        while not self.stop_flag and attempt < 5:
            attempt += 1
            cmd = self.raw_cmd.format(dev=dev).split()
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE,
                                    stderr=subprocess.PIPE)
            self._proc = proc
            threading.Thread(target=self._log_stderr, args=(proc,),
                             daemon=True).start()
            warned = False
            while not self.stop_flag:
                buf = proc.stdout.read(need)
                if not buf or len(buf) < need:
                    if proc.poll() is not None:
                        if not warned:
                            E.error("arecord 已退出(rc=%s), 采集失败(第%s次)",
                                    proc.returncode, attempt)
                            warned = True
                        break
                    time.sleep(0.05)
                    continue
                if self.drop:
                    continue
                x = np.frombuffer(buf, dtype=np.int16).astype(np.float32) / 32768.0
                if self.gain != 1.0:
                    x = np.clip(x * self.gain, -1.0, 1.0)
                try:
                    self.q.put_nowait(x)
                except queue.Full:
                    try:
                        self.q.get_nowait()      # 丢弃最旧, 防止唤醒滞后累积
                    except queue.Empty:
                        pass
                    try:
                        self.q.put_nowait(x)
                    except queue.Full:
                        pass
            if self.stop_flag:
                break
            time.sleep(1.0)          # 设备占用/释放延迟: 稍等重试
        if self._proc and self._proc.poll() is None:
            try:
                self._proc.terminate()
            except Exception:
                pass
        self._proc = None

    @staticmethod
    def _log_stderr(proc):
        try:
            for line in iter(proc.stderr.readline, b""):
                s = line.decode("utf-8", "ignore").strip()
                if s:
                    E.warning("[arecord] %s", s)
        except Exception:
            pass

    def get(self, timeout=0.5):
        try:
            return self.q.get(timeout=timeout)
        except queue.Empty:
            return None


def xdotool_key(keys, hold_ms=0):
    try:
        if hold_ms > 0:
            subprocess.Popen(["xdotool", "keydown", keys])
            time.sleep(hold_ms / 1000.0)
            subprocess.call(["xdotool", "keyup", keys])
        else:
            subprocess.call(["xdotool", "key", "--clearmodifiers", keys])
        return True
    except FileNotFoundError:
        E.warning("xdotool not found")
        return False


class Intent:
    """规则+意图匹配 (本地鲁棒: 拼音+编辑距离, 阈值保准确度)"""

    def __init__(self, cfg):
        self.cfg = cfg
        self.thr = float(cfg.get("match", {}).get("threshold", 0.72))
        self.rules = [
            (("限速", "限速牌", "限制速度"), "qa_limit"),
            (("车速", "速度", "时速", "多少码", "多少", "跑多快", "开多快"), "qa_speed"),
            (("红灯", "绿灯", "黄灯", "什么灯", "什么颜色", "信号灯", "红绿灯"), "qa_tl"),
            (("一车道", "第一车道", "变道一"), "ctl_lane1"),    # 注意: 车道指令须在 qa_lane 之前
            (("二车道", "第二车道", "变道二"), "ctl_lane2"),
            (("三车道", "第三车道", "变道三"), "ctl_lane3"),
            (("车道", "哪个道", "哪条道", "哪根道"), "qa_lane"),
            (("前方有什么", "前面有什么", "前方路况", "前面是什么"), "qa_ahead"),
            (("报警", "危险", "有危险"), "qa_alarm"),
            (("安全",), "qa_safe"),
            (("你叫什么", "你是谁"), "chat_name"),
            (("你好", "嗨"), "chat_hello"),
            (("你会什么", "能做什么", "功能"), "chat_intro"),
            (("再见", "拜拜", "退下"), "chat_bye"),
            (("打开语音", "打开播报", "开启播报", "取消静音", "别静音", "打开预警", "开启预警"), "ctl_unmute"),
            (("静音", "静默", "别说话", "安静", "关闭预警", "关掉预警", "关闭播报", "关掉播报"), "ctl_mute"),
            (("大点声", "声音大", "音量大", "大声点", "调高", "调大", "提高音量", "音量调高", "调高音量", "音量调大"), "ctl_vol_up"),
            (("小点声", "声音小", "音量小", "小声点", "调低", "调小", "降低音量", "音量调低", "调低音量", "音量调小"), "ctl_vol_down"),
            (("停止音乐", "别放了", "关掉音乐", "停止播放", "关闭音乐"), "ctl_music_stop"),
            (("音乐", "来首歌", "放首歌", "放歌", "听歌", "来点音乐", "放点音乐"), "ctl_music"),
            (("切换视图", "换视图", "换个视角", "切换画面", "切换", "换画面"), "ctl_view"),
            (("启动智驾", "开启智驾", "打开智驾", "进入智驾", "智驾启动",
              "智能驾驶", "开智驾", "开自驾", "开启自驾", "启动自驾", "进入自驾"), "ctl_drive_on"),
            (("退出智驾", "关闭智驾", "结束智驾", "退出自动驾驶",
              "退出智能驾驶", "关闭智能驾驶", "退智驾", "退出自驾", "关闭自驾", "结束自驾", "自驾"), "ctl_drive_off"),
            (("启动图像处理", "开启图像处理", "打开图像处理", "图像处理"), "ctl_enh_on"),
            (("左转", "向左", "往左", "左拐", "左边"), "ctl_left"),
            (("右转", "向右", "往右", "右拐", "右边"), "ctl_right"),
            (("直行", "往前", "前进", "向前"), "ctl_go"),
            (("停车", "刹车", "停下", "踩刹车"), "ctl_stop"),
            (("复位", "归正", "回正", "重置"), "ctl_reset"),
            (("加速", "提速"), "ctl_accel"),
        ]

    def match(self, text):
        intent, score, kw = match_intent(text, self.rules, self.thr)
        if intent:
            E.info("intent=%s score=%.2f kw=%s", intent, score, kw)
        return intent


def build_engine(cfg, root, name, cfg_path=None):
    """构建 kws/asr 统一入口:
    - 非 CPU provider 且配置了 fallback 时, 先在子进程用真实音频预检
      (rknn 失败会在 C++ 层退出/打印错误, 进程内捕获不到)
    - 预检失败 -> 自动降级(如 rknn->cpu)
    """
    cls = Kws if name == "kws" else Asr
    m = cfg.get(name, {})
    prov = m.get("provider", cfg.get("provider", "cpu"))
    fb = m.get("fallback")
    if cfg_path and prov != "cpu" and fb:
        cache = root / (".probe_%s_%s.json" % (name, prov))
        ok = None
        try:
            if cache.exists() and (time.time() - cache.stat().st_mtime) < 86400:
                ok = bool(json.loads(cache.read_text()).get("ok"))
                E.info("%s(%s) 使用预检缓存: %s", name, prov, ok)
        except Exception:
            ok = None
        if ok is None:
            E.info("%s(%s) 子进程预检中(首次可能较慢, 结果会缓存24h)...",
                   name, prov)
            ok = _probe_engine(cfg, root, name, cfg_path, cls)
            try:
                cache.write_text(json.dumps({"ok": ok, "ts": time.time()}))
            except Exception:
                pass
        if not ok:
            E.warning("%s(%s) 预检失败, 自动降级: provider=%s",
                      name, prov, fb.get("provider", "cpu"))
            return cls(cfg, root, override=fb)
        E.info("%s(%s) 预检通过", name, prov)
    try:
        eng = cls(cfg, root)
        E.info("%s: provider=%s", name, prov)
        return eng
    except Exception as e:
        if not fb:
            raise
        E.warning("%s 初始化失败(%r), 降级: provider=%s",
                  name, e, fb.get("provider", "cpu"))
        return cls(cfg, root, override=fb)


def _probe_engine(cfg, root, name, cfg_path, cls):
    """子进程用真实音频跑一遍, 返回 True/False (rknn 失败会 C++ 退出/打印错误)"""
    if name == "asr":
        body = (
            "import wave\n"
            "d = Path(root)/cfg['asr']['dir']\n"
            "w = sorted((d/'test_wavs').glob('*.wav'))[0]\n"
            "with wave.open(str(w),'rb') as f:\n"
            "    x = numpy.frombuffer(f.readframes(f.getnframes()), dtype=numpy.int16).astype(numpy.float32)/32768.0\n"
            "s = e.rec.create_stream()\n"
            "for i in range(0, len(x), 1600):\n"
            "    s.accept_waveform(16000, x[i:i+1600])\n"
            "    while e.rec.is_ready(s):\n"
            "        e.rec.decode_stream(s)\n"
            "s.accept_waveform(16000, numpy.zeros(16000, dtype=numpy.float32))\n"
            "while e.rec.is_ready(s):\n"
            "    e.rec.decode_stream(s)\n"
            "if not e.rec.get_result(s):\n"
            "    raise SystemExit(3)\n")
    else:
        body = (
            "import wave\n"
            "w = root/'audio_samples'/'wake_nihaoxiaozi_xiaoxiao.wav'\n"
            "if not w.exists():\n"
            "    raise SystemExit(3)\n"
            "with wave.open(str(w),'rb') as f:\n"
            "    x = numpy.frombuffer(f.readframes(f.getnframes()), dtype=numpy.int16).astype(numpy.float32)/32768.0\n"
            "s = e.kws.create_stream()\n"
            "got = ''\n"
            "for i in range(0, len(x), 1600):\n"
            "    s.accept_waveform(16000, x[i:i+1600])\n"
            "    while e.kws.is_ready(s):\n"
            "        e.kws.decode_stream(s)\n"
            "    got = e.kws.get_result(s) or got\n"
            "if not got:\n"
            "    raise SystemExit(3)\n")
    code = ("import json, sys\n"
            "sys.path.insert(0, %r)\n"
            "from pathlib import Path\n"
            "import numpy\n"
            "cfg = json.load(open(%r, encoding='utf-8-sig'))\n"
            "root = Path(%r)\n"
            "from voice_service import %s\n"
            "e = %s(cfg, root)\n"
            "%s") % (str(root), str(cfg_path), str(root),
                     cls.__name__, cls.__name__, body)
    bad_markers = (b"rebuild sherpa-onnx", b"Failed to run encoder",
                   b"failed to submit", b"Return code is: -1")
    try:
        r = subprocess.run([sys.executable, "-u", "-c", code],
                           capture_output=True, timeout=120)
        rc = r.returncode
        if any(mk in (r.stderr or b"") for mk in bad_markers):
            rc = rc or 9
    except Exception as e:
        E.warning("%s 预检异常: %r", name, e)
        rc = -1
    return rc == 0


class Service:
    def __init__(self, cfg_path, sim=False, events_jsonl=None, realtime=False,
                 sim_wav=None, played_log=None, duration=None):
        self.cfg = json.loads(Path(cfg_path).read_text(encoding="utf-8-sig"))
        self.root = Path(cfg_path).resolve().parent
        self.cfg_path = str(Path(cfg_path).resolve())
        self.sim = sim
        self.duration = duration
        self.prompts = Prompts(self.cfg, self.root, sim=sim)
        self.prompts.played_log = played_log
        self.intent = Intent(self.cfg)
        self.wake_cfg = self.cfg.get("wake", {
            "mode": "asr", "words": ["你好小紫", "嗨小紫"], "threshold": 0.75})
        self.events_jsonl = events_jsonl
        self.realtime = realtime
        self.jsonl_done = False
        self.sim_wav = sim_wav
        self.ev_q = queue.Queue()
        self.last_ev = {}
        self.muted = bool(self.cfg["talk"].get("mute", False))
        self.volume = int(self.cfg["audio"].get("volume", 80))
        self.kws = None
        self.asr = None
        self.asr_off = None
        self.stream_final = ""       # 命令窗流式文本(双模型融合兜底用)
        self.audio = None
        # trigger memo
        self.memo = {"alarm": -1, "state": -1, "zone": -1, "tl": -1, "limit": -1}
        self.cool = {}
        self.stop_flag = False
        self.state = "IDLE"
        self.epoch = 0
        self.cur_prio = 99
        self.playing_prio = 99          # 正在播报(已出队)的条目: 被打断时回队重播, 防丢失
        self.playing_pid = None
        self.playing_key = None         # 正在播报的"类型键"(同类型新预警可顶掉旧预警)
        self.music_pending = False
        self.music_cancel = False       # 停止音乐/R复位: 打断后不续播(与"预警打断续播"区分)
        self._say_lock = threading.Lock()
        self._q_lock = threading.Lock() # play_q 增删(同类型替换)保护
        self.play_q = queue.PriorityQueue()
        self._player_started = False
        self.start_player()

    def start_player(self):
        if self._player_started:
            return
        self._player_started = True
        threading.Thread(target=self._player_loop, daemon=True).start()

    def _player_loop(self):
        while not self.stop_flag:
            if self.music_pending and self.play_q.empty() and not self.muted:
                self.music_pending = False
                self.play_q.put((3, time.time(), "MUSIC_RESUME", None))
            try:
                prio, seq, pid, key = self.play_q.get(timeout=0.2)
            except queue.Empty:
                continue
            if self.muted and prio > 0:
                continue
            # 安全类预警(优先级0/1)保鲜期: 排队超过 2 秒 -> 已过时, 直接丢弃不播
            #   (修"车辆过近/障碍物 不实时、会排队"——宁可不播, 也不播过期信息)
            if prio <= 1 and (time.time() - seq) > 2.0:
                E.info("[过期丢弃] %s (排队 %.1fs)", pid, time.time() - seq)
                continue
            self.cur_prio = prio
            self.playing_prio = prio
            self.playing_pid = pid
            self.playing_key = key
            try:
                if pid in ("MUSIC", "MUSIC_RESUME"):
                    self.music_cancel = False      # 新一轮播放: 清除残留取消标记
                    r = self.prompts.play_music(
                        seek_ms=self.prompts.music_pos_ms)
                    if r == "interrupted":
                        if self.music_cancel:
                            self.music_cancel = False
                            self.prompts.music_pos_ms = 0   # 停止/复位打断: 不续播
                        else:
                            self.music_pending = True      # 预警打断: 等播完再续播
                    elif r == "finished":
                        self.prompts.music_pos_ms = 0
                        self.music_cancel = False
                    elif r == "failed":
                        E.warning("音乐播放失败(设备不可用), 放弃本次")
                        self.prompts.music_pos_ms = 0
                        self.music_pending = False
                        self.music_cancel = False
                else:
                    self.say(pid)
            finally:
                self.cur_prio = 99
                self.playing_prio = 99
                self.playing_pid = None
                self.playing_key = None

    def play_async(self, prio, pid, key=None):
        """入队播报. key=同类型标识(预警冷却键): 同类型新预警顶掉旧预警——
        队列里同 key 的旧条目清除; 正在播的同类直接打断且不回队(旧信息已过时)
        红绿灯防打断: 正在播 TL_RED/TL_GREEN 时, 非P0一律不打断(排队等播完), P0 仍可插队
        """
        with self._q_lock:
            if key:
                kept = []
                try:
                    while True:
                        it = self.play_q.get_nowait()
                        if it[3] == key:
                            E.info("[替换] 丢弃队列中同类型旧播报: %s -> %s", it[2], pid)
                        else:
                            kept.append(it)
                except queue.Empty:
                    pass
                for it in kept:
                    self.play_q.put(it)
            same_playing = (key and self.playing_key == key
                            and self.playing_pid not in ("MUSIC", "MUSIC_RESUME"))
            protect_tl = (prio > 0 and self.playing_pid in ("TL_RED", "TL_GREEN"))
            # 被打断的播报(如限速/提示音)回队, 播完预警后自动重播; 防"正在播的条目被 stop 吃掉"
            if (prio == 0 or prio < self.cur_prio or same_playing) and not protect_tl:
                ipid, iprio = self.playing_pid, self.playing_prio
                if ipid and iprio > prio and ipid not in ("MUSIC", "MUSIC_RESUME") \
                        and not same_playing:
                    self.play_q.put((iprio, time.time(), ipid, self.playing_key))
            if prio == 0:
                self.epoch += 1
                self.prompts.stop()      # 打断当前播放, 队列保留(优先级队列自动先出P0)
            elif (prio < self.cur_prio or same_playing) and not protect_tl:
                if same_playing:
                    E.info("[替换] 打断同类型播报: %s -> %s", self.playing_pid, pid)
                self.prompts.stop()      # 更高优先级(如预警)打断低优先级; 同类型新顶旧
            elif protect_tl and prio < self.cur_prio:
                E.info("[保护] 红绿灯播报中, %s(P%d) 排队等待", pid, prio)
            self.play_q.put((prio, time.time(), pid, key))

    def voice_reset(self):
        """ADAS 按 R 复位 -> 语音软复位: 停播报(含音乐)/清队列/清冷却/取消续播/退出对话"""
        self.epoch += 1
        self.music_cancel = self.playing_pid in ("MUSIC", "MUSIC_RESUME")
        self.music_pending = False
        self.prompts.music_pos_ms = 0
        self.prompts.stop()
        try:
            while True:
                self.play_q.get_nowait()
        except queue.Empty:
            pass
        self.cool.clear()
        E.info("[RESET] 语音软复位: 停播报/清队列/清冷却")

    def shutdown(self):
        try:
            if self.audio:
                self.audio.stop()
        except Exception:
            pass
        try:
            self.prompts.stop()
        except Exception:
            pass

    def say(self, pid):
        """播报并防回声: 播放期丢弃采集, 播完等回声尾巴过去再清队列
        音乐播放中则先让位(音乐之后会自动续播); 并发 say 串行化"""
        with self._say_lock:
            if self.cur_prio == 3 and not self.sim:
                self.prompts.stop()
            if self.audio:
                self.audio.drop = True
            try:
                self.prompts.play(pid)
            finally:
                if self.audio:
                    time.sleep(0.25)
                    self.audio.drain()
                    self.audio.drop = False

    def boot_announce(self):
        """服务就绪后播报上线提示 (talk.boot_announce 可关)"""
        if not self.cfg["talk"].get("boot_announce", True):
            return
        pid = None
        for cand in ("BOOT_READY", "BOOT"):
            if self.prompts.exists(cand):
                pid = cand
                break
        if pid:
            self._cd_ok("BOOT_EVT", 30)   # 标记: 30s内忽略ADAS boot事件(防刚就绪又收通知播两遍)
            self.say(pid)

    # ---------- 初始化模型(仿真可跳过) ----------
    def init_models(self):
        mode = self.wake_cfg.get("mode", "asr")
        if mode in ("kws", "both"):
            self.kws = build_engine(self.cfg, self.root, "kws", self.cfg_path)
        else:
            self.kws = None
            E.info("wake mode=%s: 跳过 KWS 模型加载(省启动时间)", mode)
        self.asr = build_engine(self.cfg, self.root, "asr", self.cfg_path)
        self.asr_off = OfflineAsr(self.cfg, self.root)
        self.audio = AudioIn(self.cfg, sim_wav=self.sim_wav)
        self.audio.start()
        self._apply_volume()
        self._apply_capture_volume()

    # ---------- 事件接入 ----------
    def start_event_input(self):
        if self.events_jsonl:
            threading.Thread(target=self._read_jsonl, daemon=True).start()
        else:
            threading.Thread(target=self._read_socket, daemon=True).start()

    def _read_jsonl(self):
        t0 = None
        for line in open(self.events_jsonl, encoding="utf-8"):
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            ev = json.loads(line)
            if self.realtime and "ts" in ev:
                if t0 is None:
                    t0 = ev["ts"] - time.time()
                dt = ev["ts"] - t0 - time.time()
                if dt > 0:
                    time.sleep(dt)
            self.ev_q.put(ev)
        self.jsonl_done = True

    def _read_socket(self):
        path = self.cfg["events"].get("socket", "/tmp/veh_voice.sock")
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass
        s = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        s.bind(path)
        E.info("READY: event socket %s", path)
        while not self.stop_flag:
            try:
                data, _ = s.recvfrom(4096)
            except OSError:
                continue
            for line in data.decode("utf-8", "ignore").splitlines():
                line = line.strip()
                if line:
                    try:
                        self.ev_q.put(json.loads(line))
                    except json.JSONDecodeError:
                        pass

    # ---------- 触发规则 ----------
    def _cd_ok(self, key, seconds):
        t = now_ms()
        if t - self.cool.get(key, -1e9) < seconds * 1000:
            return False
        self.cool[key] = t
        return True

    def _zone(self):
        z = self.last_ev.get("zone", ZONE_C)
        return z if z in (ZONE_C, ZONE_L, ZONE_R) else ZONE_C

    def map_event(self, ev):
        """返回 [(prompt_id, priority, cooldown_key, cooldown_s)] (边沿触发, 防重复)"""
        out = []
        alarm = int(ev.get("alarm", AL_NONE))
        state = int(ev.get("state", S_INIT))
        tl = int(ev.get("tl", TL_UNKNOWN))
        limit = int(ev.get("limit", 0))
        zone = int(ev.get("zone", ZONE_C))
        speed = int(round(float(ev.get("speed", 0.0))))
        obs = int(ev.get("obs", 0))   # 障碍物危险通道进行中(RK 标记; 老版事件无此字段=0, 行为不变)

        changed = (alarm, state, zone) != (self.memo["alarm"], self.memo["state"], self.memo["zone"])

        if changed:
            if alarm == AL_RED_LIGHT_RUN or state == S_SIGNAL_RUN:
                out.append(("RED_RUN", 0, "RED_RUN", self.cfg["cooldowns"]["RED_RUN"]))
            elif alarm == AL_PED or state == S_PED_BRAKE:
                pid = {ZONE_L: "PED_L", ZONE_R: "PED_R"}.get(zone, "PED_C")
                out.append((pid, 0, "PED", self.cfg["cooldowns"]["PED"]))
            elif alarm == AL_FCW:
                out.append(("FCW_URGENT", 0, "FCW", self.cfg["cooldowns"]["FCW"]))
            elif alarm == AL_OBS:
                pid = {ZONE_L: "OBS_L", ZONE_R: "OBS_R"}.get(zone, "OBS_C")
                out.append((pid, 1, "OBS", self.cfg["cooldowns"]["OBS"]))
            elif alarm == AL_SOLID_LINE or state == S_BLOCKED:
                out.append(("SOLID", 1, "SOLID", self.cfg["cooldowns"]["SOLID"]))
            elif alarm == AL_OVERTAKE:
                n = max(1, min(150, speed))
                sp = f"SPEED_{n}" if self.prompts.exists(f"SPEED_{n}") else "QA_NOT_READY"
                out.append((sp, 1, "OVER_SPEED", self.cfg["cooldowns"]["OVER"]))
                out.append(("OVER", 1, "OVER_TAIL", self.cfg["cooldowns"]["OVER"]))
            elif alarm == AL_SIDE or state == S_SIDE_WARN:
                side = int(ev.get("side", -1))
                pid = "SIDE_L" if (side == 1 or zone == ZONE_L) else "SIDE_R"
                out.append((pid, 2, "SIDE", self.cfg["cooldowns"]["SIDE"]))
            elif state == S_FCW_BRAKE and not obs:
                # 障碍物确认窗口内不播"前车过近"(等 ~0.13s 由 AL_OBS 播"前方障碍物");
                #   车辆来源(贴脸点刹) obs=0 -> 照常播
                pid = {ZONE_L: "CAR_NEAR_L", ZONE_R: "CAR_NEAR_R"}.get(zone, "CAR_NEAR_C")
                out.append((pid, 1, "NEAR", self.cfg["cooldowns"]["CAR_NEAR"]))

        # --- 红绿灯: 颜色边沿 + 15s 冷却(同色不重复) ---
        if tl in (TL_RED, TL_GREEN) and tl != self.memo["tl"]:
            pid = "TL_RED" if tl == TL_RED else "TL_GREEN"
            out.append((pid, 2, f"TL_{tl}", self.cfg["cooldowns"]["TL"]))

        # --- 道路提示 ---
        # 斑马线播报已改为"识别到就播"(RK 侧检出上升沿直接 say("ZEBRA")),
        #   刹车仍由状态机在"很接近框底"时执行; 此处不再按状态播报(防延迟重复)
        if state == S_STOP_SIGN and state != self.memo["state"]:
            out.append(("STOP_SIGN", 2, "STOP_SIGN", self.cfg["cooldowns"]["STOP_SIGN"]))
        if state in (S_TURN_L, S_TURN_R) and state != self.memo["state"]:
            pid = "LANE_L" if state == S_TURN_L else "LANE_R"
            out.append((pid, 2, "LANE", self.cfg["cooldowns"]["LANE"]))
        if state in (S_JUNC_L, S_JUNC_R, S_JUNC_S) and state != self.memo["state"]:
            # 路口转向/直行 (决策帧 14/15/16): 优先新词条, 缺音频回退"变道"词条 (直行无回退)
            if state == S_JUNC_S:
                if self.prompts.exists("JUNC_S"):
                    out.append(("JUNC_S", 2, "JUNC_S", self.cfg["cooldowns"]["LANE"]))
            else:
                want = "JUNC_L" if state == S_JUNC_L else "JUNC_R"
                pid = want if self.prompts.exists(want) else ("LANE_L" if state == S_JUNC_L else "LANE_R")
                out.append((pid, 2, "JUNC", self.cfg["cooldowns"]["LANE"]))
        if limit > 0 and limit != self.memo["limit"]:
            pid = f"LIMIT_{limit}"
            if self.prompts.exists(pid):
                out.append((pid, 2, f"LIMIT_{limit}", self.cfg["cooldowns"]["LIMIT"]))

        self.memo["alarm"] = alarm
        self.memo["state"] = state
        self.memo["zone"] = zone
        self.memo["tl"] = tl
        self.memo["limit"] = limit
        return out

    def handle_events_auto(self):
        """仿真/无对话时的事件处理线程"""
        while not self.stop_flag:
            try:
                ev = self.ev_q.get(timeout=0.2)
            except queue.Empty:
                if self.events_jsonl and self.jsonl_done:
                    return
                continue
            if int(ev.get("boot", 0)) and "alarm" not in ev and "state" not in ev:
                if (not self.muted) and self.prompts.exists("BOOT_READY") \
                        and self._cd_ok("BOOT_EVT", 30):
                    self.play_async(2, "BOOT_READY")   # ADAS 启动: 播报上线提示
                continue
            if "setvol" in ev and "alarm" not in ev and "state" not in ev:
                try:
                    v = max(0, min(100, int(ev["setvol"])))
                except (TypeError, ValueError):
                    v = None
                if v is not None:
                    self.volume = v
                    self._apply_volume()
                    E.info("[VOL] UI 设置音量 %d%%", v)   # M1 音量条
                continue
            if "say" in ev and "alarm" not in ev and "state" not in ev:
                pid = str(ev.get("say", ""))
                if (not self.muted) and self.prompts.exists(pid) \
                        and self._cd_ok("say:" + pid, 3):
                    self.play_async(2, pid)    # ADAS 侧请求播报(如 NZP_ON/OFF, 3s去重)
                continue
            self.last_ev = ev
            if int(ev.get("reset", 0)):
                self.voice_reset()
            for pid, prio, key, cd in self.map_event(ev):
                if self.muted and prio > 0:
                    continue
                if not self._cd_ok(key, cd):
                    continue
                self.play_async(prio, pid, key)   # 带类型键: 同类型新预警顶掉旧预警

    # ---------- 问答 ----------
    def answer(self, text):
        it = self.intent.match(text)
        if not it:
            return ["QA_NOT_READY"]
        ev = self.last_ev
        if it == "qa_speed":
            n = max(0, min(150, int(round(float(ev.get("speed", 0.0))))))
            pid = f"SPEED_{n}" if n >= 1 else "QA_NOT_READY"
            return [pid] if self.prompts.exists(pid) else ["QA_NOT_READY"]
        if it == "qa_limit":
            lim = int(ev.get("limit", 0))
            pid = f"QA_LIMIT_{lim}"
            return [pid] if self.prompts.exists(pid) else ["QA_NO_LIMIT"]
        if it == "qa_tl":
            tl = int(ev.get("tl", TL_UNKNOWN))
            return [{TL_RED: "QA_TL_RED", TL_GREEN: "QA_TL_GREEN"}.get(tl, "QA_TL_UNKNOWN")]
        if it == "qa_lane":
            lane = int(ev.get("lane", 2))
            lane = 2 if lane not in (1, 2, 3) else lane
            return [f"QA_LANE_{lane}"]
        if it == "qa_ahead":
            alarm = int(ev.get("alarm", 0))
            m = {AL_RED_LIGHT_RUN: "RED_RUN", AL_SOLID_LINE: "SOLID", AL_PED: "PED_C",
                 AL_FCW: "FCW_URGENT", AL_SIDE: "SIDE_L", AL_OVERTAKE: "OVER", AL_OBS: "OBS_C"}
            return [m[alarm]] if alarm in m else ["QA_NO_ALARM"]
        if it == "qa_alarm":
            alarm = int(ev.get("alarm", 0))
            m = {AL_RED_LIGHT_RUN: "RED_RUN", AL_SOLID_LINE: "SOLID", AL_PED: "PED_C",
                 AL_FCW: "FCW_URGENT", AL_SIDE: "SIDE_L", AL_OVERTAKE: "OVER", AL_OBS: "OBS_C"}
            return [m[alarm]] if alarm in m else ["QA_NO_ALARM"]
        if it == "qa_safe":
            return ["QA_SAFE"]
        if it == "chat_hello":
            return ["CHAT_HELLO"]
        if it == "chat_name":
            return ["CHAT_NAME"] if self.prompts.exists("CHAT_NAME") else ["CHAT_HELLO"]
        if it == "chat_intro":
            return ["CHAT_INTRO"]
        if it == "chat_bye":
            return ["CHAT_BYE"]
        if it == "ctl_music":
            if not self.prompts.exists("MUSIC"):
                return ["QA_NOT_READY"]
            self.prompts.music_pos_ms = 0
            self.music_pending = False
            self.play_async(3, "MUSIC")     # 最低优先级, 可被预警打断; 对话线程继续听
            return ["ACK_OK"]
        if it == "ctl_music_stop":
            self.music_cancel = self.playing_pid in ("MUSIC", "MUSIC_RESUME")
            self.prompts.music_pos_ms = 0
            self.music_pending = False
            self.prompts.stop()
            try:
                while True:
                    self.play_q.get_nowait()
            except queue.Empty:
                pass
            return ["ACK_OK"]
        if it == "ctl_mute":
            self.muted = True
            self.prompts.music_pos_ms = 0
            self.music_pending = False
            self.prompts.stop()
            return ["ACK_MUTE"]
        if it == "ctl_unmute":
            self.muted = False
            return ["ACK_UNMUTE"]
        if it == "ctl_vol_up":
            self.volume = min(100, self.volume + 10)
            self._apply_volume()
            return ["ACK_VOL_UP"]
        if it == "ctl_vol_down":
            self.volume = max(0, self.volume - 10)
            self._apply_volume()
            return ["ACK_VOL_DOWN"]
        if it == "ctl_drive_on":
            if not self.sim:
                xdotool_key("z", 0)            # ADAS: 切 M3 并进入 NZP 3D 界面
            self._cd_ok("say:NZP_ON", 3)       # 去重: ADAS 进入界面还会发 say 事件
            return ["NZP_ON"] if self.prompts.exists("NZP_ON") else ["ACK_DRIVE_ON"]
        if it == "ctl_drive_off":
            if not self.sim:
                xdotool_key("Escape", 0)       # ADAS: 退出 NZP 3D 界面
            self._cd_ok("say:NZP_OFF", 3)      # 去重: ADAS 退出界面还会发 say 事件
            return ["NZP_OFF"] if self.prompts.exists("NZP_OFF") else ["ACK_DRIVE_OFF"]
        if it == "ctl_enh_on":
            if not self.sim:
                xdotool_key("i", 0)            # ADAS: 按当前模式批量开"自动"(M1三路/M2以太网/M3前视+后视)
            return ["ENH_ON"] if self.prompts.exists("ENH_ON") else ["ACK_OK"]
        keys = {"ctl_view": ("Tab", 0), "ctl_left": ("Left", 0), "ctl_right": ("Right", 0),
                "ctl_go": ("Up", 0), "ctl_stop": ("space", 0), "ctl_reset": ("r", 0),
                "ctl_accel": ("Shift_L", 2000), "ctl_lane1": ("1", 0),
                "ctl_lane2": ("2", 0), "ctl_lane3": ("3", 0)}
        if it in keys:
            if not self.sim:
                k, hold = keys[it]
                xdotool_key(k, hold)
            return ["ACK_OK"]
        return ["QA_NOT_READY"]

    def _apply_volume(self):
        if self.sim:
            E.info("[VOL] %d%%", self.volume)
            return
        cmd = self.cfg["audio"].get("mixer_cmd", "")
        if cmd:
            subprocess.call(shlex.split(cmd.format(
                vol=self.volume, card=resolve_playback_card())))

    def _apply_capture_volume(self):
        """USB 麦: 先关 AGC 再设增益(启动时各应用一次; 名字可在 config 改)"""
        if self.sim:
            return
        card = resolve_capture_card()
        agc = self.cfg["audio"].get("capture_agc_cmd", "")
        if agc:
            rc = subprocess.call(shlex.split(agc.format(card=card)),
                                 stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
            E.info("capture AGC off (cmd rc=%s)", rc)
        cmd = self.cfg["audio"].get("capture_mixer_cmd", "")
        if cmd:
            vol = int(self.cfg["audio"].get("capture_volume", 60))
            rc = subprocess.call(shlex.split(cmd.format(vol=vol, card=card)),
                                 stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
            E.info("capture volume: %d%% (cmd rc=%s)", vol, rc)

    # ---------- 对话 FSM ----------
    def run_dialog_forever(self):
        """实时模式: 唤醒(ASR鲁棒匹配/KWS可配) -> 我在 -> ASR端点 -> 规则意图 -> 回复"""
        ep = self.cfg["endpoint"]
        a = self.audio
        vad_th = float(self.cfg["audio"].get("vad_rms", 0.008))
        mode = self.wake_cfg.get("mode", "asr")
        words = self.wake_cfg.get("words", ["你好小紫", "嗨小紫"])
        wake_thr = float(self.wake_cfg.get("threshold", 0.85))
        use_kws = mode in ("kws", "both") and self.kws is not None
        use_asr = mode in ("asr", "both") and self.asr is not None
        E.info("wake mode=%s kws=%s asr=%s threshold=%.2f",
               mode, use_kws, use_asr, wake_thr)
        wake_stream = self.asr.new_stream() if use_asr else None
        last_partial, last_change = "", now_ms()
        last_reset = now_ms()

        def enter_dialog(src):
            E.info("WAKE[%s]", src)
            e = self.epoch
            self.say("WK_ACK")
            if self.epoch != e:
                return
            text = self.listen(a, ep, vad_th, e)
            if self.epoch != e:
                return
            if text:
                E.info("[识别] %s", text)
                acts = self.answer(text)
                if acts == ["QA_NOT_READY"] and self.stream_final \
                        and self.stream_final != text:
                    acts2 = self.answer(self.stream_final)   # 双模型融合: 换流式文本再试
                    if acts2 != ["QA_NOT_READY"]:
                        E.info("[融合] 流式文本命中: %s", self.stream_final)
                        acts = acts2
                for pid in acts:
                    if self.epoch != e:
                        break
                    self.say(pid)
            else:
                E.info("ASR: <empty>")
                if self.cfg["talk"].get("timeout_prompt", False):
                    self.say("TIMEOUT")

        while not self.stop_flag:
            x = a.get()
            if x is None:
                continue
            src = None
            if use_kws:
                r = self.kws.feed(x)
                if r:
                    src = f"kws:{r}"
            if use_asr:
                rms = float(np.sqrt(np.mean(x * x)))
                txt = self.asr.feed(wake_stream, x)
                t_now = now_ms()
                if len(txt) > 60:                       # 幻觉风暴保护: 重置
                    self.asr.reset(wake_stream)
                    last_partial, txt = "", ""
                    last_reset = t_now
                if txt and txt != last_partial:
                    last_partial, last_change = txt, t_now
                    if self.cfg["talk"].get("log_partial"):
                        E.info("[wake-asr] rms=%.3f %s", rms, txt)
                    score, w = detect_wake(txt, words, wake_thr)
                    if score >= wake_thr:
                        src = f"asr:{w}({score:.2f})"
                elif last_partial and (t_now - last_change) > 4000:
                    self.asr.reset(wake_stream)
                    last_partial = ""
                if t_now - last_reset > 15000:          # 周期重置防累积
                    self.asr.reset(wake_stream)
                    last_partial = ""
                    last_reset = t_now
            if src:
                if use_asr:
                    self.asr.reset(wake_stream)
                    last_partial = ""
                enter_dialog(src)

    def listen(self, a, ep, vad_th, e=None):
        try:
            a.drain()                      # 丢掉播放回声尾巴(双保险)
        except Exception:
            pass
        st = self.asr.new_stream()
        t0 = now_ms()
        last_text = ""
        last_change = t0
        last_voice = t0
        speech = False
        rms_list = []
        buf = deque(maxlen=max(1, int(ep["max_utterance_ms"] / CHUNK_MS) + 2))
        while not self.stop_flag:
            if e is not None and self.epoch != e:
                self.asr.reset(st)
                return ""
            x = a.get()
            if x is None:
                continue
            buf.append(x)
            rms = float(np.sqrt(np.mean(x * x)))
            rms_list.append(rms)
            t = now_ms()
            if rms >= vad_th:
                last_voice = t
                speech = True
            txt = self.asr.feed(st, x)
            if txt and txt != last_text:
                last_text = txt
                last_change = t
                if self.cfg["talk"].get("log_partial"):
                    E.info("[听] rms=%.3f %s", rms, txt)
            # 端点
            if last_text and (t - last_change) >= ep["partial_stable_ms"]:
                break
            if speech and (t - last_voice) >= ep["trailing_silence_ms"]:
                break
            if (t - t0) >= ep["max_utterance_ms"]:
                break
            if not speech and (t - t0) >= ep["no_speech_timeout_ms"]:
                self.asr.reset(st)
                return ""
        final = self.asr.feed(st, np.zeros(CHUNK, dtype=np.float32))
        self.asr.reset(st)
        final = last_text or final
        self.stream_final = final            # 流式文本留存: 离线无命中时融合兜底
        off = ""
        if self.asr_off is not None and buf:
            try:
                off = self.asr_off.decode(np.concatenate(buf))
            except Exception as ex:
                E.warning("offline ASR 解码异常: %s", ex)
        if off:
            if off != final:
                E.info("[离线] %s (流式: %s)", off, final or "-")
            final = off
        if rms_list:
            E.info("[音量] 命令窗 rms 平均=%.3f 峰值=%.3f",
                   sum(rms_list) / len(rms_list), max(rms_list))
        if final and re.search(r"(.)\1{2,}", final):   # 重复字符=爆音幻觉
            E.info("[听] 判定为噪声(重复字符), 丢弃: %s", final)
            return ""
        return final

    # ---------- 仿真入口 ----------
    def run_sim_dialog(self, transcripts_file):
        """用文本模拟用户语音, 验证 KWS(跳过)->答句; 需要 events 提供状态"""
        ep = self.cfg["endpoint"]
        lines = [l.strip() for l in open(transcripts_file, encoding="utf-8")
                 if l.strip() and not l.startswith("#")]
        for line in lines:
            if line == "WAKE":
                self.say("WK_ACK")
                continue
            E.info("ASR(sim): %s", line)
            acts = self.answer(line)
            for pid in acts:
                self.say(pid)
            time.sleep(0.1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="config.json")
    ap.add_argument("--events-jsonl")
    ap.add_argument("--realtime", action="store_true")
    ap.add_argument("--sim-wav")
    ap.add_argument("--sim-dialog")
    ap.add_argument("--played-log")
    ap.add_argument("--no-models", action="store_true")
    ap.add_argument("--sim-audio", action="store_true",
                    help="只记录播放ID不调用aplay (无音频设备仿真)")
    ap.add_argument("--duration", type=float, default=0)
    ap.add_argument("--log", default="INFO")
    args = ap.parse_args()

    logging.basicConfig(level=getattr(logging, args.log.upper(), logging.INFO),
                        format="%(asctime)s %(levelname)s %(message)s")

    sim = bool(args.events_jsonl or args.sim_dialog or args.sim_wav or args.sim_audio)
    svc = Service(args.config, sim=sim, events_jsonl=args.events_jsonl,
                  realtime=args.realtime, sim_wav=args.sim_wav,
                  played_log=args.played_log, duration=args.duration)

    def _on_sig(*_):
        svc.stop_flag = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)
    if args.duration:
        threading.Timer(args.duration,
                        lambda: setattr(svc, "stop_flag", True)).start()

    if args.sim_dialog:
        if not args.no_models:
            svc.init_models()
        svc.start_event_input()
        threading.Thread(target=svc.handle_events_auto, daemon=True).start()
        time.sleep(0.3)
        svc.run_sim_dialog(args.sim_dialog)
        # 等事件/播放(含音乐续播)完成, 最长 args.duration 或 12s
        t_end = time.time() + (args.duration or 12)
        while time.time() < t_end and not svc.stop_flag:
            if svc.play_q.empty() and not svc.music_pending \
                    and svc.cur_prio == 99:
                break
            time.sleep(0.2)
        time.sleep(0.3)
        return
    if args.events_jsonl and args.no_models:
        svc.start_event_input()
        svc.handle_events_auto()
        while not svc.play_q.empty():
            time.sleep(0.1)
        time.sleep(0.6)
        return
    if args.sim_wav:
        svc.init_models()
        svc.start_event_input()
        threading.Thread(target=svc.handle_events_auto, daemon=True).start()
        try:
            svc.run_dialog_forever()
        finally:
            svc.shutdown()
        return
    if args.no_models:
        # 仅监听 socket + 触发播报 (闭环验证用, 无模型)
        svc.start_event_input()
        svc.handle_events_auto()
        return

    # 板端实时模式
    svc.init_models()
    svc.start_event_input()
    svc.boot_announce()                   # 就绪播报: "系统正常，语音播报就绪"
    threading.Thread(target=svc.handle_events_auto, daemon=True).start()
    try:
        svc.run_dialog_forever()
    finally:
        svc.shutdown()


if __name__ == "__main__":
    main()
