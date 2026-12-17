#!/bin/bash
set -e
cd .
g++ -O2 -std=c++17 -I. .tmp/map_shot.cpp adas_bev.cpp adas_canvas_cv.cpp adas_state.cpp adas_cockpit.cpp adas_tl.cpp $(pkg-config --cflags --libs opencv4) -o .tmp/map_shot
.tmp/map_shot
