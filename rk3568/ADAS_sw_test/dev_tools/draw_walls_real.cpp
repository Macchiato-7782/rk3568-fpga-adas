// draw_walls_real.cpp : 正式渲染器截图 (感知圈 + 三面墙, 模拟激光/红外)
#include "adas_chase.h"
#include "adas_cockpit.h"
#include "adas_canvas_cv.h"
#include <opencv2/opencv.hpp>
using namespace adas;

static void shot_kinds(Output o, int kind, int dx, float tsec, const char* fn)
{
    cv::Mat img(540, 960, CV_8UC3, cv::Scalar(9, 14, 24));
    CvCanvas c(img);
    std::vector<DetBox> fd, rd;
    if (kind > 0) {
        DetBox d; d.x = 290 + dx; d.y = 130; d.w = 60; d.h = 80;
        if (kind == 6) { d.cat = 6; d.coco = 11; }      // 锥桶
        else if (kind == 3) { d.cat = 2; d.coco = 0; }  // 行人
        else { d.cat = 0; d.coco = 2; }                 // 轿车
        fd.push_back(d);
    }
    std::vector<std::vector<Pt2>> fl, rl;
    int lt[2] = { LT_DASHED, LT_DASHED };
    BevCalib cal;
    render_chase(c, o, fd, fl, rd, rl, lt, cal, tsec, 1.0f, 640, 360);
    {
        CvCanvas c2(img);
        c2.fillRect(300, 6, 380, 34, Color(9, 14, 24, 255));
        c2.textCenter(300, 10, 380, 24, "AUTONOMOUS - PERCEPTION VIEW", 15.0f, Color(140, 244, 255), true);
        // 预览遮罩: 渲染器的中文报警条/底部状态 (Qt 实机会正常显示中文)
        if (o.alarm != AL_NONE) {
            c2.fillRect(250, 136, 460, 36, Color(9, 14, 24, 255));
            c2.textCenter(250, 140, 460, 28, "ALARM - OBSTACLE AHEAD", 18.0f, Color(248, 113, 113), true);
        }
        c2.fillRect(340, 500, 300, 30, Color(9, 14, 24, 255));
        c2.textCenter(340, 504, 300, 22, "DRIVE   LANE 2/3", 14.0f, Color(120, 255, 200), true);
    }
    cv::imwrite(fn, img);
    std::printf("saved %s\n", fn);
}

static void shot(Output o, bool cone, float tsec, const char* fn)
{
    shot_kinds(o, cone ? 6 : 0, -20, tsec, fn);
}

int main()
{
    Output o; o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT; o.speed = 28;
    o.tl_color = TL_UNKNOWN;
    // v1: 正常行驶 (激光 4m, 无红外) -> 只有感知圈, 无墙
    o.laser_ok = true; o.laser_dist = 4.0f; o.ir_side[0] = o.ir_side[1] = false;
    shot(o, false, 3.2f, ".tmp/real_v1_normal.png");
    // v2: 障碍物 1.4m -> 三面墙 + 中心锥桶贴在墙前 (最远 1.5m)
    o.laser_dist = 1.1f;
    shot(o, true, 4.1f, ".tmp/real_v2_16.png");
    // v3: 激光 0.35m (<=0.40m, 变道窗口) -> 前墙变黄 + 障碍物报警
    o.laser_dist = 0.35f; o.alarm = AL_OBS;
    shot(o, true, 5.3f, ".tmp/real_v3_yellow.png");
    // v4: 右红外触发 (0.4s 确认后) -> 右墙红, 前墙正常
    o.alarm = AL_NONE; o.laser_dist = 1.8f;
    o.ir_side[0] = false; o.ir_side[1] = true;
    shot(o, true, 6.2f, ".tmp/real_v4_ir.png");
    // v5: 激光 0.08m (<=100mm) -> 前墙变红 + 障碍物报警
    o.ir_side[1] = false; o.laser_dist = 0.08f; o.alarm = AL_OBS;
    shot(o, true, 7.1f, ".tmp/real_v5_red.png");
    // v6: 激光 1.5m (最远) -> 墙最小/最远 (道路尽头)
    o.laser_dist = 1.2f; o.alarm = AL_NONE;
    shot(o, true, 8.0f, ".tmp/real_v6_far.png");
    // v7: 激光 0.8m -> 墙明显放大
    o.laser_dist = 0.8f;
    shot(o, true, 8.8f, ".tmp/real_v7_08.png");
    // v8: 激光 0.25m (<=0.40m) -> 前墙黄
    o.laser_dist = 0.25f; o.alarm = AL_OBS;
    shot(o, true, 9.6f, ".tmp/real_v8_yellow025.png");
    // v17: 激光 0.20m (边界) -> 前墙红
    o.laser_dist = 0.20f; o.alarm = AL_OBS;
    shot(o, true, 9.9f, ".tmp/real_v17_red020.png");
    // v9: 变道到 1 道, 激光 1.2m -> 墙跟着自车走 (自车居中)
    o.ego_lane = 1; o.laser_dist = 1.2f; o.alarm = AL_NONE;
    shot(o, true, 16.0f, ".tmp/real_v9_lane1.png");
    // v10: 变道到 3 道, 激光 1.2m
    o.ego_lane = 3;
    shot(o, true, 24.0f, ".tmp/real_v10_lane3.png");
    // v11: 激光 1.51m -> 超出最远 1.5m, 回到扫描模式 (无墙)
    o.ego_lane = 2; o.laser_dist = 1.21f; o.alarm = AL_NONE;
    shot(o, true, 32.0f, ".tmp/real_v11_over150.png");
    // v12: 视觉车 + 激光 1.2m -> 车后沿贴墙
    o.laser_dist = 1.2f;
    shot_kinds(o, 1, 0, 40.0f, ".tmp/real_v12_car_wall.png");
    // v13: 行人 + 激光 0.8m -> 贴墙
    o.laser_dist = 0.8f;
    shot_kinds(o, 3, 0, 41.0f, ".tmp/real_v13_ped_wall.png");
    // v14: 车略偏 + 激光 0.4m -> 仍在墙前
    o.laser_dist = 0.4f;
    shot_kinds(o, 1, -30, 42.0f, ".tmp/real_v14_car_off_wall.png");
    // 扫描模式不同相位 (检查左右圆弧无封口弦)
    o.laser_dist = 4.0f; o.alarm = AL_NONE;
    shot(o, false, 51.0f, ".tmp/real_scan_p1.png");
    shot(o, false, 52.3f, ".tmp/real_scan_p2.png");
    shot(o, false, 53.7f, ".tmp/real_scan_p3.png");
    // v15: 中间墙在 (激光1.0m) + 右红外 -> 右红墙必须同时出现
    o.ego_lane = 2; o.laser_dist = 1.0f; o.ir_side[1] = true; o.alarm = AL_OBS;
    shot(o, true, 61.0f, ".tmp/real_v15_front_plus_ir.png");
    // v16: 中间墙在 + 左红外
    o.ir_side[0] = true; o.ir_side[1] = false;
    shot(o, true, 62.0f, ".tmp/real_v16_front_plus_irL.png");
    return 0;
}
