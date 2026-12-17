# -*- coding: utf-8 -*-
"""对话(文本模拟)流程检查: WK_ACK -> 问答/控制 -> 回复"""
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
log = Path(sys.argv[1]) if len(sys.argv) > 1 else here / "played_dialog.log"
lines = [l.strip() for l in log.read_text(encoding="utf-8").splitlines() if l.strip()]

expected = ["WK_ACK", "SPEED_35", "QA_TL_UNKNOWN", "QA_LANE_2",
            "ACK_UNMUTE", "ACK_OK", "ACK_OK", "CHAT_INTRO", "CHAT_BYE"]
print("played:", lines)
ok = lines == expected
if not ok:
    print("FAIL expected:", expected)
print("DIALOG TEST", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
