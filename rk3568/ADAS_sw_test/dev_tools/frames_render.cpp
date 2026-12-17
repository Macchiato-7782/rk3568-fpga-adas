// frames_render.cpp : 闭环验证 —— 文档示例帧 -> VehLink::parseFrame -> Output -> 正式渲染截图
#include "adas_chase.h"
#include "adas_cockpit.h"
#include "adas_canvas_cv.h"
#include "veh_link.h"
#include <opencv2/opencv.hpp>
#include <cstdio>
using namespace adas;

static void shot(Output o, bool cone, float tsec, const char* fn)
{
    cv::Mat img(540, 960, CV_8UC3, cv::Scalar(9, 14, 24));
    CvCanvas c(img);
    std::vector<DetBox> fd, rd;
    if (cone) {
        DetBox d; d.x = 300; d.y = 130; d.w = 40; d.h = 80;
        d.cat = 6; d.coco = 11;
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

int main()
{
    struct Case { const char* name; bool cone; const uint8_t b[14]; } cs[] = {
        {"f1_1200_none", true,  {0xAA,0x55,0x01,0x81,0x08,0xB0,0x04,0x00,0x30,0x05,0x01,0x64,0x00,0x7B}},
        {"f2_850_irR",   true,  {0xAA,0x55,0x02,0x81,0x08,0x52,0x03,0x00,0x12,0x05,0x01,0x65,0x00,0xD7}},
        {"f3_invalid",   false, {0xAA,0x55,0x03,0x81,0x08,0xFF,0xFF,0x03,0x30,0x02,0x01,0x66,0x00,0x7A}},
        {"f4_400_irLR",  true,  {0xAA,0x55,0x04,0x81,0x08,0x90,0x01,0x00,0x03,0x05,0x05,0x67,0x00,0xB8}},
    };
    for (auto& c : cs) {
        VehLink::Status st;
        const bool ok = VehLink::parseFrame(c.b, st);
        std::printf("%s: parse=%d valid=%d dist_mm=%d L1=%d L2=%d hold=%d stream=%d state=%d up=%u crcOK/frame=%d\n",
                    c.name, (int)ok, (int)st.valid, st.dist_mm, (int)st.l1_obj, (int)st.l2_obj,
                    (int)st.laser_hold, (int)st.streaming, st.adas_state, st.uptime_s, (int)ok);
        Output o; o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT; o.speed = 28;
        o.tl_color = TL_UNKNOWN;
        o.laser_ok = st.valid && st.dist_mm > 0;                 // 与 main_sw_test 一致
        o.laser_dist = o.laser_ok ? st.dist_mm / 1000.0f : -1.0f;
        o.ir_side[0] = st.l1_obj;
        o.ir_side[1] = st.l2_obj;
        if (o.alarm == AL_NONE && ((o.laser_ok && o.laser_dist <= 0.20f) ||
                                   o.ir_side[0] || o.ir_side[1]))
            o.alarm = AL_OBS;
        char fn[96]; std::snprintf(fn, sizeof fn, ".tmp/fr_%s.png", c.name);
        shot(o, c.cone, 4.0f, fn);
    }
    return 0;
}
