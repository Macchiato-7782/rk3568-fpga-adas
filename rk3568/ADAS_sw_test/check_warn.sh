#!/bin/bash
# 编译告警体检
cd .
for f in main_sw_test.cpp frame_source.cpp; do
  echo "== $f =="
  g++ -std=c++17 -O2 -Wall -fPIC -DHAS_RKNN \
      $(pkg-config --cflags Qt5Widgets) $(pkg-config --cflags opencv4) \
      -Iinclude -c $f -o /tmp/w.o 2>&1 | grep -E "warning" | head -12
  echo "----"
done
echo WARNCHECK_DONE
