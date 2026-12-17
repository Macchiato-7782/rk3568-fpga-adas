// map_shot.cpp : M3 右列 (render_map_fwd) 简化感知墙截图
#include "adas_bev.h"
#include "adas_canvas_cv.h"
#include <opencv2/opencv.hpp>
#include <cstdio>
using namespace adas;

static void shot_fd(Output o, const std::vector<DetBox>& fd, float tsec, const char* fn)
{
    cv::Mat img(540, 300, CV_8UC3, cv::Scalar(9, 14, 24));
    CvCanvas c(img);
    std::vector<DetBox> rd;
    std::vector<std::vector<Pt2>> fl;
    int lt[2] = { LT_DASHED, LT_DASHED };
    BevCalib cal;
    render_map_fwd(c, o, fd, fl, lt, rd, cal, tsec, 640, 360);
    cv::imwrite(fn, img);
    std::printf("saved %s\n", fn);
}

static void shot(Output o, const char* fn)
{
    shot_fd(o, {}, 4.0f, fn);
}

int main()
{
    Output o; o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT; o.speed = 28;
    o.tl_color = TL_UNKNOWN;
    o.laser_ok = true; o.laser_dist = 4.0f;
    shot(o, ".tmp/map0_normal.png");
    o.laser_dist = 1.2f;
    shot(o, ".tmp/map1_12.png");
    o.laser_dist = 1.1f;
    shot(o, ".tmp/map1b_14.png");
    o.laser_dist = 0.25f; o.alarm = AL_OBS;
    shot(o, ".tmp/map2_025_yellow.png");
    o.laser_dist = 0.10f;
    shot(o, ".tmp/map3_010_red.png");
    o.alarm = AL_OBS; o.laser_dist = 1.2f; o.ir_side[1] = true;
    shot(o, ".tmp/map4_irR.png");
    o.laser_dist = 4.0f; o.ir_side[0] = true; o.ir_side[1] = false;
    shot(o, ".tmp/map5_irL_only.png");
    // 变道到 1 道: 墙/自车一起居中, 车道整体平移
    o.ir_side[0] = false; o.laser_ok = true; o.laser_dist = 1.2f; o.ego_lane = 1;
    shot(o, ".tmp/map6_lane1.png");
    // 超过 1.5m -> 右列也不画墙
    o.ego_lane = 2; o.laser_dist = 1.21f;
    shot(o, ".tmp/map7_over150.png");
    // 只报警、无墙 (确认底部红条是否报警相关)
    o.ir_side[0] = false; o.ir_side[1] = false; o.laser_ok = true;
    o.laser_dist = 4.0f; o.alarm = AL_OBS; o.ego_lane = 2;
    shot(o, ".tmp/map8_alarm_only.png");
    // 视觉车 + 激光 1.2m -> 车图标贴到墙条
    o.alarm = AL_NONE; o.laser_dist = 1.2f;
    DetBox car; car.x = 290; car.y = 110; car.w = 60; car.h = 80;
    car.cat = 0; car.coco = 2;
    shot_fd(o, { car }, 60.0f, ".tmp/map9_fusion_car.png");
    return 0;
}
