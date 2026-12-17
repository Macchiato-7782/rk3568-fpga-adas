#!/bin/bash
set -e
cd .
g++ -O2 -std=c++17 -I. .tmp/frames_render.cpp adas_chase.cpp adas_canvas_cv.cpp adas_state.cpp adas_cockpit.cpp veh_link.cpp $(pkg-config --cflags --libs opencv4) -o .tmp/frames_render
.tmp/frames_render
