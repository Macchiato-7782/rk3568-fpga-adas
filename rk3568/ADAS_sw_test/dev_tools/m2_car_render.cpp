// m2_car_render.cpp : 单辆车图标, 验证自车居中平移是否作用于其他机动车
#include "adas_cockpit.h"
#include "adas_canvas_cv.h"
#include <opencv2/opencv.hpp>
using namespace adas;

static cv::Mat g_img;
static void frame(const Output& o, float tsec, const std::vector<DetBox>& dets)
{
    g_img = cv::Mat(200, 1280, CV_8UC3, cv::Scalar(11, 20, 31));
    CvCanvas c(g_img);
    int lt[2] = { LT_DASHED, LT_DASHED };
    std::vector<std::vector<Pt2>> lanes;
    HudCfg cfg; cfg.chinese = false;
    render_cockpit(c, o, dets, lanes, lt, 30.0f, 100, "UDP", cfg, tsec);
}

int main()
{
    Output o; o.state = S_DRIVE; o.speed = 30; o.arrow = AR_STRAIGHT; o.tl_color = TL_GREEN;
    std::vector<DetBox> dets;
    { DetBox d; d.x = 540; d.y = 260; d.w = 120; d.h = 120; d.cat = 0; dets.push_back(d); }   // 一辆车
    { DetBox d; d.x = 580; d.y = 40; d.w = 80; d.h = 200; d.cat = 4; d.tl_state = 1; dets.push_back(d); } // 红灯柱
    float t = 1.0f;
    for (int lane = 1; lane <= 3; ++lane)
    {
        o.ego_lane = lane;
        for (int i = 0; i < 120; ++i) { t += 0.033f; frame(o, t, dets); }
        char fn[64]; snprintf(fn, sizeof(fn), ".tmp/car_lane%d.png", lane);
        cv::imwrite(fn, g_img);
    }
    printf("ok\n");
    return 0;
}
