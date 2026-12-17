#==============================================================================
# ADAS_sw_test Makefile (板端 RK3568 / PC WSL 自测)
#------------------------------------------------------------------------------
#  板端: make adas         Qt5 + rknn 真感知 (RK3568, buildroot Qt5.14/OpenCV3.4)
#  PC : make pcui          Qt5 + SimPerception 自测
#  PC : make pc_render     OpenCV 画布渲染自测 (无 Qt 环境也可)
#  PC : make test_state    状态机单元测试
#  板端: make lane_test    车道线图片验证工具 (图片输入, 输出叠加图)
#------------------------------------------------------------------------------
CXX ?= g++
STD = -std=c++17 -O2 -Wall -fPIC

RKNN_INC = include
RKNN_LIB = lib

OPENCV_CFLAGS = $(shell pkg-config --cflags opencv4 2>/dev/null || pkg-config --cflags opencv)
OPENCV_LIBS   = $(shell pkg-config --libs opencv4 2>/dev/null || pkg-config --libs opencv)
QT_CFLAGS     = $(shell pkg-config --cflags Qt5Widgets 2>/dev/null)
QT_LIBS       = $(shell pkg-config --libs Qt5Widgets 2>/dev/null)

CORE_SRC  = adas_state.cpp adas_cockpit.cpp adas_bev.cpp adas_chase.cpp veh_link.cpp
CANVAS_QT = adas_canvas_qt.cpp
CANVAS_CV = adas_canvas_cv.cpp
SIM_SRC   = adas_perception.cpp frame_source.cpp adas_tl.cpp

# ---- 板端: Qt + rknn 真感知 ----
adas: main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) lane_detect.cpp voice_tap.cpp
	$(CXX) $(STD) -DHAS_RKNN $(QT_CFLAGS) $(OPENCV_CFLAGS) -I$(RKNN_INC) \
		main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) lane_detect.cpp voice_tap.cpp -o adas \
		$(QT_LIBS) $(OPENCV_LIBS) -L$(RKNN_LIB) -lrknnrt -lpthread

# ---- 板端 GPU 版: 视图控件改 QOpenGLWidget(需 eglfs 运行) ----
adas_gl: main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) lane_detect.cpp voice_tap.cpp
	$(CXX) $(STD) -DHAS_RKNN -DADAS_GL $(QT_CFLAGS) $(OPENCV_CFLAGS) -I$(RKNN_INC) \
		main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) lane_detect.cpp voice_tap.cpp -o adas_gl \
		$(QT_LIBS) $(OPENCV_LIBS) -L$(RKNN_LIB) -lrknnrt -lpthread

# ---- 板端 GPU视频版: 仅视频视图走 GL 纹理(GPU缩放; 其余界面不变; 桌面/X11下使用) ----
adas_glv: main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) lane_detect.cpp voice_tap.cpp
	$(CXX) $(STD) -DHAS_RKNN -DADAS_VIDEO_GL $(QT_CFLAGS) $(OPENCV_CFLAGS) -I$(RKNN_INC) \
		main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) lane_detect.cpp voice_tap.cpp -o adas_glv \
		$(QT_LIBS) $(OPENCV_LIBS) -L$(RKNN_LIB) -lrknnrt -lpthread

# ---- PC 自测: Qt + SimPerception ----
pcui: main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) voice_tap.cpp
	$(CXX) $(STD) $(QT_CFLAGS) $(OPENCV_CFLAGS) \
		main_sw_test.cpp $(CORE_SRC) $(CANVAS_QT) $(SIM_SRC) voice_tap.cpp -o pcui \
		$(QT_LIBS) $(OPENCV_LIBS) -lpthread

# ---- PC 渲染自测: OpenCV 画布 ----
pc_render: pc_render_test.cpp $(CORE_SRC) $(CANVAS_CV) $(SIM_SRC)
	$(CXX) $(STD) $(OPENCV_CFLAGS) \
		pc_render_test.cpp $(CORE_SRC) $(CANVAS_CV) $(SIM_SRC) -o pc_render_test \
		$(OPENCV_LIBS) -lpthread

# ---- PC 效果预览: 合成数据 -> PNG (锥桶/水马/斑马线/气流) ----
pc_preview: pc_preview.cpp adas_state.cpp adas_cockpit.cpp adas_bev.cpp adas_chase.cpp $(CANVAS_CV)
	$(CXX) $(STD) $(OPENCV_CFLAGS) \
		pc_preview.cpp adas_state.cpp adas_cockpit.cpp adas_bev.cpp adas_chase.cpp $(CANVAS_CV) \
		-o pc_preview $(OPENCV_LIBS) -lpthread

# ---- PC 图像增强效果离线预览 (LUT 套图对比 + 曲线图) ----
enh_prev: enh_prev.cpp
	$(CXX) $(STD) $(OPENCV_CFLAGS) enh_prev.cpp -o enh_prev $(OPENCV_LIBS)

# ---- 状态机单元测试 ----
test_state: test_state.cpp adas_state.cpp veh_link.cpp
	$(CXX) $(STD) test_state.cpp adas_state.cpp veh_link.cpp -o test_state -lm

# ---- 红绿灯判色单元测试 (合成色块, 含历史 bug 回归) ----
test_tl: test_tl.cpp adas_tl.cpp
	$(CXX) $(STD) $(OPENCV_CFLAGS) test_tl.cpp adas_tl.cpp -o test_tl \
		$(OPENCV_LIBS)

# ---- 板端车道线图片验证 ----
lane_test: lane_test.cpp lane_detect.cpp
	$(CXX) $(STD) $(OPENCV_CFLAGS) -I$(RKNN_INC) \
		lane_test.cpp lane_detect.cpp -o lane_test \
		$(OPENCV_LIBS) -L$(RKNN_LIB) -lrknnrt -lpthread

# ---- eglfs/GL 显示探针 (定位大屏黑屏: raster/mixed/gl 三模式) ----
ui_probe: ui_probe.cpp
	$(CXX) $(STD) $(QT_CFLAGS) ui_probe.cpp -o ui_probe $(QT_LIBS)

# ---- 决策串口自测 (不依赖 UI/感知): VEH_PORT=/dev/ttyS3 ./veh_test
veh_test: veh_test.cpp veh_link.cpp
	$(CXX) $(STD) veh_test.cpp veh_link.cpp -o veh_test

clean:
	rm -f adas adas_gl adas_glv pcui pc_render_test test_state test_tl lane_test ui_probe veh_test

.PHONY: clean
