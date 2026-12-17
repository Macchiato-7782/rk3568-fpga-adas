// m2_lane_render.cpp : M2 座舱小地图"自车居中 + 线型随车道"渲染验证
#include "adas_cockpit.h"
#include "adas_canvas_cv.h"
#include <opencv2/opencv.hpp>
using namespace adas;

static cv::Mat g_img;

static void frame(const Output& o, float tsec, const std::vector<DetBox>& dets,
                  int lt0, int lt1)
{
    g_img = cv::Mat(200, 1280, CV_8UC3, cv::Scalar(11, 20, 31));
    CvCanvas c(g_img);
    int lt[2] = { lt0, lt1 };
    std::vector<std::vector<Pt2>> lanes;
    HudCfg cfg; cfg.chinese = false;
    render_cockpit(c, o, dets, lanes, lt, 30.0f, 100, "UDP", cfg, tsec);
}

int main()
{
    Output o; o.state = S_DRIVE; o.speed = 30; o.arrow = AR_STRAIGHT; o.tl_color = TL_GREEN;
    std::vector<DetBox> dets;
    float t = 1.0f;

    // 场景A: 自车左线=红实线 右线=绿虚线 (经典"左边实线不能左变道")
    o.ego_lane = 1;
    for (int i = 0; i < 120; ++i) { t += 0.033f; frame(o, t, dets, LT_SOLID, LT_DASHED); }
    cv::imwrite(".tmp/m2_lane1_types.png", g_img);

    o.ego_lane = 2;
    for (int i = 0; i < 120; ++i) { t += 0.033f; frame(o, t, dets, LT_SOLID, LT_DASHED); }
    cv::imwrite(".tmp/m2_lane2_types.png", g_img);

    o.ego_lane = 3;
    for (int i = 0; i < 120; ++i) { t += 0.033f; frame(o, t, dets, LT_DASHED, LT_SOLID); }
    cv::imwrite(".tmp/m2_lane3_types.png", g_img);

    printf("ok\n");
    return 0;
}
