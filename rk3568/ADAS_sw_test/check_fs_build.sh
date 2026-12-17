#!/bin/bash
# frame_source.cpp 板端路径编译检查
cd .
g++ -std=c++17 -O2 -Wall -fPIC -DHAS_RKNN \
    $(pkg-config --cflags Qt5Widgets) $(pkg-config --cflags opencv4) \
    -Iinclude -c frame_source.cpp -o /tmp/fs.o 2>&1 | grep -E "error" | head -15
if [ -f /tmp/fs.o ]; then echo FS_COMPILE_OK; else echo FS_COMPILE_FAIL; fi
