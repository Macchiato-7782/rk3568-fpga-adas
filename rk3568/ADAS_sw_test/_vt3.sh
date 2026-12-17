#!/bin/bash
cd . || exit 1
make veh_test > /tmp/vt2.log 2>&1 && echo "VEHTEST_OK" || { echo "FAIL"; grep -iE '\berror\b' /tmp/vt2.log | head -8; }
python3 - <<'PY'
import os, pty, subprocess, sys, time, select
m, s = pty.openpty(); name = os.ttyname(s)
p = subprocess.Popen(["./veh_test", name, "1"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
buf = b""; t0 = time.time()
while time.time() - t0 < 1.2:
    r, _, _ = select.select([m], [], [], 0.2)
    if r:
        try: buf += os.read(m, 8192)
        except OSError: break
out = p.communicate()[0].decode(errors="replace")
print(out.strip().splitlines()[0] if out.strip() else "(no output)")
n = len(buf)//12
print("帧数=%d 首帧=%s" % (n, " ".join("%02X"%b for b in buf[:12]) if n else "-"))
sys.exit(0 if n > 0 else 1)
PY
rm -f veh_test
