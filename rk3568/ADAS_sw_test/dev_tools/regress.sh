#!/bin/bash
cd .
echo "== HAS_RKNN 语法检查 (板端代码路径) =="
g++ -std=c++17 -O2 -fPIC -DHAS_RKNN $(pkg-config --cflags Qt5Widgets 2>/dev/null) $(pkg-config --cflags opencv4 2>/dev/null) -Iinclude -c main_sw_test.cpp -o /tmp/main_sw_rknn.o 2>&1 | grep -e "error" | head -8
echo "(无输出=编译通过)"
echo "== pcui 编译 =="
make pcui 2>&1 | grep -e "error" | head -8
ls -l pcui | awk '{print $5, $9}'
echo "== test_tl =="
make test_tl 2>&1 | grep -e "error" | head -4
./test_tl 2>&1 | tail -1
