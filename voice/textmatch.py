# -*- coding: utf-8 -*-
"""
textmatch.py : 本地鲁棒文本匹配 (拼音 + 编辑距离; 保证准确度)
- 归一化: 去空白/标点, 全角转半角, 小写
- 相似度: 精确 > 拼音序列相等 > 拼音/字符编辑距离相似度
- 关键词匹配: 直接子串优先, 否则滑窗近似匹配, 阈值可配
依赖: pypinyin (纯 Python, 随板端离线 wheel 一起安装; 缺失时退化为字符匹配)
"""
import re
import unicodedata

try:
    from pypinyin import lazy_pinyin
except Exception:          # 板端未装 pypinyin 时退化
    lazy_pinyin = None

_PUNCT = re.compile(r"[\s,，。.!！?？、;；:：\"'“”‘’()（）\[\]【】\-—~·<>《》/\\|+*=#@$%^&_]+")
_CHAR_PY_CACHE = {}   # 单字 -> 拼音
_STR_PY_CACHE = {}    # 归一化整串 -> 拼音列表


def norm(text):
    if not text:
        return ""
    t = unicodedata.normalize("NFKC", text)
    t = _PUNCT.sub("", t)
    return t.lower()


def py(text):
    """返回拼音音节列表(无声调); pypinyin 缺失时返回字符列表
    带两级缓存(字符级+整串级): 一次意图匹配上千次调用 -> 毫秒级
    """
    t = norm(text)
    if not t:
        return []
    c = _STR_PY_CACHE.get(t)
    if c is not None:
        return c
    if lazy_pinyin is None:
        out = list(t)
    else:
        out = []
        for ch in t:
            if "\u4e00" <= ch <= "\u9fff":
                r = _CHAR_PY_CACHE.get(ch)
                if r is None:
                    r = lazy_pinyin(ch)[0]
                    _CHAR_PY_CACHE[ch] = r
                out.append(r)
            else:
                out.append(ch)
    if len(_STR_PY_CACHE) > 4096:
        _STR_PY_CACHE.clear()
    _STR_PY_CACHE[t] = out
    return out


def _lev(a, b):
    if len(a) < len(b):
        a, b = b, a
    prev = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        cur = [i]
        for j, cb in enumerate(b, 1):
            cur.append(min(prev[j] + 1, cur[j - 1] + 1,
                           prev[j - 1] + (ca != cb)))
        prev = cur
    return prev[-1]


def _ratio(a, b):
    if not a and not b:
        return 1.0
    m = max(len(a), len(b))
    return 1.0 - _lev(a, b) / m if m else 0.0


def sim(a, b):
    """0..1; 精确/拼音相等/编辑距离 (不做单字符包含加成, 防误触发)"""
    na, nb = norm(a), norm(b)
    if not na or not nb:
        return 0.0
    if na == nb:
        return 1.0
    pa, pb = py(na), py(nb)
    if pa == pb:
        return 0.97
    s_py = _ratio(pa, pb)
    s_ch = _ratio(na, nb)
    return max(s_py, s_ch)


def contains_rough(text, kw, thr):
    """text 是否包含 kw (允许近似). 返回最佳得分"""
    t, k = norm(text), norm(kw)
    if not t or not k:
        return 0.0
    if k in t:
        return 1.0
    best = 0.0
    n = len(k)
    for w in {n - 1, n, n + 1}:
        if w <= 0:
            continue
        for i in range(0, len(t) - w + 1):
            best = max(best, sim(t[i:i + w], k))
            if best >= 1.0:
                return best
    # 拼音级滑窗 (处理同音不同字, 长度按音节数; 含声母模糊 zh/ch/sh->z/c/s 抗口音)
    pt, pk = py(t), py(k)
    pt_f, pk_f = _fuzzy_py(pt), _fuzzy_py(pk)
    m = len(pk)
    for w in {m - 1, m, m + 1}:
        if w <= 0:
            continue
        for i in range(0, len(pt) - w + 1):
            best = max(best, _ratio(pt[i:i + w], pk),
                       _ratio(pt_f[i:i + w], pk_f))
            if best >= 0.97:
                return best
    return best


def match_intent(text, rules, thr=0.72):
    """rules: [(keys, intent), ...] 按顺序; 返回 (intent, score, keyword)
    同分时优先更长(更具体)的关键词: "退出智能驾驶" 应命中 off 而非被 on 的"智能驾驶"抢
    """
    best = (None, 0.0, "")
    for keys, intent in rules:
        for k in keys:
            s = contains_rough(text, k, thr)
            if s >= thr and (s > best[1] or (s == best[1] and len(k) > len(best[2]))):
                best = (intent, s, k)
    return best


def _fuzzy_py(sylls):
    """声母模糊: zh/ch/sh -> z/c/s (提升 ASR 同音鲁棒性)"""
    out = []
    for s in sylls:
        if s.startswith("zh"):
            s = "z" + s[2:]
        elif s.startswith("ch"):
            s = "c" + s[2:]
        elif s.startswith("sh"):
            s = "s" + s[2:]
        out.append(s)
    return out


def wake_score(text, word):
    """唤醒词得分: 返回 (最佳得分, 最佳窗口音节列表)
    - 词长<=3: 只允许整词长度窗口(防"孩子"命中"嗨小紫")
    - 词长>=4: 允许 m-1/m/m+1 窗口(容忍漏字/多字)
    """
    t, w = _fuzzy_py(py(norm(text))), _fuzzy_py(py(norm(word)))
    if not t or not w:
        return 0.0, []
    m = len(w)
    wins = {m} if m <= 3 else {m - 1, m, m + 1}
    best, best_win = 0.0, []
    for win in wins:
        if win <= 0:
            continue
        for i in range(0, len(t) - win + 1):
            s = _ratio(t[i:i + win], w)
            if s > best:
                best, best_win = s, t[i:i + win]
            if best >= 1.0:
                return best, best_win
    return best, best_win


def detect_wake(text, words, thr=0.75):
    """返回 (score, word)
    - 前缀硬约束: 词长>=4 要求前2音节一致; 词长==3 要求前1音节一致
    - 3字词: 吃 0.09 折扣时要求尾音节一致(防"你好请问"命中"你好小")
    """
    best_s, best_w = 0.0, ""
    t = _fuzzy_py(py(norm(text)))
    for w in words:
        pw = _fuzzy_py(py(norm(w)))
        if not t or not pw:
            continue
        need = 2 if len(pw) >= 4 else 1
        ok_prefix = False
        for i in range(0, len(t) - need + 1):
            if _ratio(t[i:i + need], pw[:need]) >= 1.0:
                ok_prefix = True
                break
        if not ok_prefix:
            continue
        eff = thr - (0.09 if len(pw) == 3 else 0.0)
        s, win = wake_score(text, w)
        if len(pw) == 3 and s < thr:
            if not (win and win[-1] == pw[-1]):     # 尾字必须一致才吃折扣
                continue
        if s >= eff and s > best_s:
            best_s, best_w = s, w
    if best_w:
        return best_s, best_w
    return 0.0, ""
