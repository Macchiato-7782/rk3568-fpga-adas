#!/bin/bash
#==============================================================================
# 板端路径编译检查 (只编译不链接):
#   [1/2] 普通版   -DHAS_RKNN
#   [2/2] GL视频版 -DHAS_RKNN -DADAS_VIDEO_GL
#==============================================================================
cd . || exit 1
PCFLAGS="$(pkg-config --cflags Qt5Widgets) $(pkg-config --cflags opencv4)"
OK=1

echo "== [1/2] 普通版 (-DHAS_RKNN) =="
rm -f /tmp/mst_ok.o
g++ -std=c++17 -O2 -Wall -fPIC -DHAS_RKNN $PCFLAGS -Iinclude -c main_sw_test.cpp -o /tmp/mst_ok.o 2>&1 | grep -E "error" | head -15
if [ -f /tmp/mst_ok.o ]; then echo "OK: adas"; else echo "FAIL: adas"; OK=0; fi

echo "== [2/2] GL视频版 (-DHAS_RKNN -DADAS_VIDEO_GL) =="
rm -f /tmp/mst_glv.o
g++ -std=c++17 -O2 -Wall -fPIC -DHAS_RKNN -DADAS_VIDEO_GL $PCFLAGS -Iinclude -c main_sw_test.cpp -o /tmp/mst_glv.o 2>&1 | grep -E "error" | head -15
if [ -f /tmp/mst_glv.o ]; then echo "OK: adas_glv"; else echo "FAIL: adas_glv"; OK=0; fi

[ $OK -eq 1 ] && echo BOARD_COMPILE_OK || echo BOARD_COMPILE_FAIL
