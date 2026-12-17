# -*- coding: utf-8 -*-
"""触发规则/冷却/去重 仿真结果检查"""
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
log = Path(sys.argv[1]) if len(sys.argv) > 1 else here / "played.log"
lines = [l.strip() for l in log.read_text(encoding="utf-8").splitlines() if l.strip()]

expected = {"LIMIT_40", "TL_RED", "RED_RUN", "PED_L", "FCW_URGENT", "OBS_R",
            "SOLID", "SPEED_55", "OVER", "SIDE_L", "ZEBRA", "STOP_SIGN",
            "LANE_L", "TL_GREEN"}
actual = set(lines)

print("played:", lines)
ok = True
if actual != expected:
    print("FAIL set mismatch")
    print("  missing:", expected - actual)
    print("  extra:", actual - expected)
    ok = False
if lines.count("RED_RUN") != 1:
    print("FAIL RED_RUN duplicated:", lines.count("RED_RUN"))
    ok = False
if lines.count("TL_RED") != 1 or lines.count("TL_GREEN") != 1:
    print("FAIL TL duplicated")
    ok = False
if lines.count("ZEBRA") != 1:
    print("FAIL ZEBRA duplicated:", lines.count("ZEBRA"))
    ok = False
# 优先级: P0(RED_RUN) 先于 P1(SOLID) 先于 P2(ZEBRA)
try:
    if not (lines.index("RED_RUN") < lines.index("SOLID") < lines.index("ZEBRA")):
        print("FAIL priority order")
        ok = False
except ValueError:
    ok = False

print("TRIGGER TEST", "PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
