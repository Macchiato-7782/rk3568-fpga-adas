#!/bin/bash
set -e
cd .
g++ -O2 -std=c++17 -I. .tmp/draw_walls_real.cpp adas_chase.cpp adas_canvas_cv.cpp adas_state.cpp adas_cockpit.cpp $(pkg-config --cflags --libs opencv4) -o .tmp/draw_walls_real
.tmp/draw_walls_real
