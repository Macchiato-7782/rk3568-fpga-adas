#!/bin/bash
# 编译并运行 LUT 交叉检查(输出到 Windows 侧目录)
cd .
g++ -std=c++17 -O2 lut_xcheck.cpp -o /tmp/xchk $(pkg-config --cflags --libs opencv4) 2>&1 | head -10
N="./增强效果预览/网络素材"
/tmp/xchk "$N/night_1.jpg" 1 > x_c_night.txt
/tmp/xchk "$N/exit_2.jpg"  3 > x_c_hidr.txt
/tmp/xchk "$N/fog_1.jpg"   4 > x_c_haze.txt
ls -l x_c_*.txt
echo XCHECK_RUN_DONE
