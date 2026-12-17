//==============================================================================
// pc_preview.cpp : 新功能效果预览 (合成数据 -> PNG, 不需要板子/相机)
//   M2 座舱小地图 / M2 视频HUD / M3 右列 / 3D 追视
//   内容: 锥桶/水马图标; 预警变红; 斑马线(随行驶距离逼近后消失); 加速气流(左右)
// 用法: ./pc_preview <输出目录>
//==============================================================================
#include "adas_state.h"
#include "adas_canvas_cv.h"
#include "adas_cockpit.h"
#include "adas_bev.h"
#include "adas_chase.h"
#include <opencv2/opencv.hpp>
#include <cstdio>
#include <string>

using namespace adas;

static std::vector<std::vector<Pt2>> make_lanes_1280()
{
    std::vector<std::vector<Pt2>> L(4);
    auto mk = [&](int i, float xb, float xt) {
        for (int k = 0; k <= 4; ++k) {
            float t = k / 4.0f;
            L[i].push_back(Pt2(xb + (xt - xb) * t, 720.0f - t * 420.0f));
        }
    };
    mk(0, 300, 560); mk(1, 480, 600); mk(2, 800, 680); mk(3, 980, 720);
    return L;
}
static std::vector<std::vector<Pt2>> make_lanes_640()
{
    std::vector<std::vector<Pt2>> L(4);
    auto mk = [&](int i, float xb, float xt) {
        for (int k = 0; k <= 4; ++k) {
            float t = k / 4.0f;
            L[i].push_back(Pt2(xb + (xt - xb) * t, 360.0f - t * 210.0f));
        }
    };
    mk(0, 150, 280); mk(1, 240, 300); mk(2, 400, 340); mk(3, 490, 360);
    return L;
}

// 合成道路背景 (M2 视频区预览用)
static void draw_bg(cv::Mat& m, float t)
{
    const int W = m.cols, H = m.rows;
    for (int y = 0; y < 240; y++) {
        float k = y / 240.0f;
        cv::line(m, cv::Point(0, y), cv::Point(W - 1, y),
                 cv::Scalar(150 + 60 * k, 120 + 80 * k, 60 + 140 * k));
    }
    cv::rectangle(m, cv::Rect(0, 240, W, H - 240), cv::Scalar(80, 95, 75), -1);
    cv::Point road[4] = { {400, H}, {880, H}, {660, 240}, {620, 240} };
    cv::fillConvexPoly(m, road, 4, cv::Scalar(95, 95, 100));
    cv::line(m, cv::Point(400, H), cv::Point(620, 240), cv::Scalar(230, 230, 230), 3);
    cv::line(m, cv::Point(880, H), cv::Point(660, 240), cv::Scalar(230, 230, 230), 3);
    float off = fmodf(t * 160.0f, 44.0f);
    for (float y = 240.0f + off; y < H; y += 44.0f) {
        float k = (y - 240.0f) / (H - 240.0f);
        float x1 = 640.0f - 20.0f * (1.0f - k);
        float d = y + 18.0f; if (d > H) d = H;
        float k2 = (d - 240.0f) / (H - 240.0f);
        float x3 = 640.0f - 20.0f * (1.0f - k2);
        cv::line(m, cv::Point((int)x1, (int)y), cv::Point((int)x3, (int)d),
                 cv::Scalar(235, 235, 235), 3);
    }
}

static cv::Mat zoom_map(const cv::Mat& img)
{
    cv::Mat crop = img(cv::Rect(0, 0, 432, img.rows)).clone();
    cv::Mat big;
    cv::resize(crop, big, cv::Size(), 2.4, 2.4, cv::INTER_NEAREST);
    return big;
}

int main(int argc, char** argv)
{
    std::string out_dir = (argc > 1) ? argv[1] : ".";
    std::string mk = "mkdir -p \"" + out_dir + "\"";
    system(mk.c_str());

    HudCfg cfg; cfg.chinese = false;
    BevCalib cal;
    int lt[2] = { LT_DASHED, LT_DASHED };

    // ---- 合成目标 (M2 用 1280x720) ----
    std::vector<DetBox> m2;
    { DetBox d; d.x = 600; d.y = 500; d.w = 36;  d.h = 52; d.cat = 6; d.coco = 11; d.conf = 0.82f; d.label = "cone";  m2.push_back(d); }
    { DetBox d; d.x = 556; d.y = 430; d.w = 24;  d.h = 34; d.cat = 6; d.coco = 11; d.conf = 0.71f; d.label = "cone";  m2.push_back(d); }
    { DetBox d; d.x = 770; d.y = 468; d.w = 120; d.h = 46; d.cat = 6; d.coco = 12; d.conf = 0.78f; d.label = "water"; m2.push_back(d); }

    // ---- 合成目标 (M3 / 3D 用 640x360) ----
    std::vector<DetBox> bv;
    { DetBox d; d.x = 300; d.y = 200; d.w = 18; d.h = 26; d.cat = 6; d.coco = 11; d.conf = 0.80f; d.label = "cone";  bv.push_back(d); }
    { DetBox d; d.x = 278; d.y = 168; d.w = 12; d.h = 17; d.cat = 6; d.coco = 11; d.conf = 0.66f; d.label = "cone";  bv.push_back(d); }
    { DetBox d; d.x = 500; d.y = 190; d.w = 60; d.h = 24; d.cat = 6; d.coco = 12; d.conf = 0.75f; d.label = "water"; bv.push_back(d); }

    auto lanes2 = make_lanes_1280();
    auto lanes1 = make_lanes_640();

    // ================= 动画演示: M2 座舱 加速->松开 (气流动态) =================
    if (argc > 2 && std::string(argv[2]) == "anim")
    {
        std::string out = out_dir + "/M2_flow_demo.mp4";
        cv::VideoWriter vw(out, cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 30.0,
                           cv::Size(1280, 200));
        if (!vw.isOpened()) { printf("VIDEO_OPEN_FAIL\n"); return 1; }
        float tsec = 0.0f, speed = 40.0f;
        for (int i = 0; i < 210; ++i) {              // 7 秒: 静止1s -> 加速3s -> 滑行3s
            tsec += 1.0f / 30.0f;
            float acc = 0.0f;
            if (i >= 30 && i < 120) { acc = 18.0f; speed = std::min(65.0f, speed + 18.0f / 30.0f); }
            cv::Mat img(200, 1280, CV_8UC3);
            CvCanvas c(img);
            Output o;
            o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
            o.speed = speed; o.accel = acc; o.accel_ui = (acc > 0.0f);
            o.zebra = true; o.zebra_dist = 10.0f;
            o.speed_limit = 40;
            render_cockpit(c, o, m2, lanes2, lt, 30.0f, 100, "SIM", cfg, tsec,
                           {}, -1, false, false);
            vw.write(img);
        }
        vw.release();
        printf("saved %s\n", out.c_str());
        return 0;
    }

    // ================= M2 座舱小地图: 图标(正常/预警) + 斑马线逼近 =================
    for (int warn = 0; warn <= 1; ++warn)
    {
        cv::Mat img(200, 1280, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = warn ? S_FCW_BRAKE : S_DRIVE;
        o.ego_lane = 2; o.arrow = AR_STRAIGHT;
        o.zebra = true; o.zebra_dist = 10.0f;
        o.speed_limit = 40;
        o.alarm = warn ? AL_OBS : AL_NONE;
        std::vector<DetBox> dets = m2;
        if (warn) dets[0].danger = true;
        render_cockpit(c, o, dets, lanes2, lt, 30.0f, 100, "SIM", cfg, warn ? 3.1f : 3.0f,
                       {}, -1, false, false);
        cv::Mat big = zoom_map(img);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M2_cockpit_%s.png", out_dir.c_str(), warn ? "warn" : "icons");
        cv::imwrite(fn, big);
        printf("saved %s\n", fn);
    }
    {   // 斑马线逼近序列: 12m / 5m / 1.5m
        std::vector<cv::Mat> panels;
        const float ds[3] = { 12.0f, 5.0f, 1.5f };
        for (int k = 0; k < 3; ++k) {
            cv::Mat img(200, 1280, CV_8UC3);
            CvCanvas c(img);
            Output o;
            o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
            o.zebra = true; o.zebra_dist = ds[k];
            o.speed_limit = 40;
            std::vector<DetBox> dets = m2;
            render_cockpit(c, o, dets, lanes2, lt, 30.0f, 100, "SIM", cfg, 3.0f,
                           {}, -1, false, false);
            panels.push_back(zoom_map(img));
        }
        cv::Mat strip;
        cv::hconcat(panels, strip);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M2_cockpit_zebra.png", out_dir.c_str());
        cv::imwrite(fn, strip);
        printf("saved %s\n", fn);
    }

    // ================= 规划路线 (M2 座舱): 直行 / 钻空 / 报警截断 / 变道 / 梗阻 =================
    {
        struct RouteCase { const char* name; float cone_x, cone_y; bool alarm; int turn; bool block; };
        const RouteCase rc[5] = {
            { "route_straight", -1.0f,          -1.0f,          false, 0, false },  // 无障碍: 青色直行线
            { "route_weave",     0.50f * 1280,  0.62f * 720,    false, 0, false },  // 车道内锥桶: 橙色钻空
            { "route_stop",      0.50f * 1280,  0.62f * 720,    true,  0, false },  // AL_OBS 报警: 红色截断
            { "route_lanechg",  -1.0f,          -1.0f,          false, 2, false },  // 打灯右变道: 白色大箭头
            { "route_block",     0.50f * 1280,  0.62f * 720,    false, 0, true  },  // 左右都有车: 黄色截断
        };
        for (const auto& k : rc)
        {
            cv::Mat img(200, 1280, CV_8UC3);
            CvCanvas c(img);
            Output o;
            o.state = k.alarm ? S_FCW_BRAKE : (k.turn ? S_TURN_R : S_DRIVE);
            o.ego_lane = 2;
            o.arrow = k.turn ? AR_RIGHT : AR_STRAIGHT;
            o.speed = 40.0f;
            o.alarm = k.alarm ? AL_OBS : AL_NONE;
            o.turn_cmd = k.turn;
            std::vector<DetBox> dets;
            if (k.block)
            {
                DetBox m;   // 自车道内 大目标(车): 大 + 无变化率空间 -> 绕不过
                m.x = 0.45f * 1280; m.y = 0.56f * 720; m.w = 140; m.h = 150;
                m.cat = 0; m.coco = 2; m.conf = 0.85f; m.label = "car";
                dets.push_back(m);
                DetBox l;   // 左邻道有车 -> 不可借左 (中心 x≈418 落在左道 [300,480])
                l.x = 0.28f * 1280; l.y = 0.56f * 720; l.w = 120; l.h = 140;
                l.cat = 0; l.coco = 2; l.conf = 0.8f; l.label = "car";
                dets.push_back(l);
                DetBox r;   // 右邻道有车 -> 不可借右 (中心 x≈956 落在右道 [800,980])
                r.x = 0.70f * 1280; r.y = 0.56f * 720; r.w = 120; r.h = 140;
                r.cat = 0; r.coco = 2; r.conf = 0.8f; r.label = "car";
                dets.push_back(r);
            }
            else if (k.cone_x > 0.0f)
            {
                DetBox d;
                d.x = k.cone_x; d.y = k.cone_y; d.w = 36; d.h = 64;
                d.cat = 6; d.coco = 11; d.conf = 0.82f; d.label = "cone"; d.danger = true;
                dets.push_back(d);
            }
            if (k.turn != 0)
            {
                // 变道演示: 先走几帧(车道2), 第 8 帧起执行变道(已切到车道3, 动画过渡中) -> 可见 S 形
                float tt = 0.0f;
                for (int i = 0; i < 16; ++i)
                {
                    tt += 1.0f / 30.0f;
                    Output o2 = o;
                    o2.ego_lane  = (i < 8) ? 2 : 3;
                    o2.turn_cmd  = (i < 8) ? 0 : 2;
                    o2.state     = (i < 8) ? S_DRIVE : S_TURN_R;
                    render_cockpit(c, o2, dets, lanes2, lt, 30.0f, 100, "SIM", cfg, tt,
                                   {}, -1, false, false);
                }
            }
            else
            {
                render_cockpit(c, o, dets, lanes2, lt, 30.0f, 100, "SIM", cfg, 3.0f,
                               {}, -1, false, false);
            }
            cv::Mat big = zoom_map(img);
            char fn[512];
            snprintf(fn, sizeof(fn), "%s/preview_M2_%s.png", out_dir.c_str(), k.name);
            cv::imwrite(fn, big);
            printf("saved %s\n", fn);
        }
    }

    // ========== M2 主屏: 一级(贴脸点刹,常亮红框无报警) / 二级(前车危险,闪红报警) ==========
    {
        std::vector<cv::Mat> panels;
        for (int lv = 1; lv <= 2; ++lv)
        {
            cv::Mat img(720, 1280, CV_8UC3);
            draw_bg(img, 3.0f);
            CvCanvas c(img);
            Output o;
            o.state = S_FCW_BRAKE; o.ego_lane = 2; o.arrow = AR_NONE;
            o.speed = 30.0f; o.brake_light = true;
            o.alarm = (lv == 2) ? AL_FCW : AL_NONE;   // 二级才报警
            std::vector<DetBox> dets;
            {   // 前方最近的车
                DetBox d; d.x = 560; d.y = 300; d.w = 170; d.h = 190;
                d.cat = 0; d.coco = 2; d.conf = 0.88f; d.label = "car 0.88";
                dets.push_back(d);
            }
            {   // 远处车 (不该被标红)
                DetBox d; d.x = 300; d.y = 330; d.w = 90; d.h = 100;
                d.cat = 0; d.coco = 2; d.conf = 0.71f; d.label = "car 0.71";
                dets.push_back(d);
            }
            render_video_hud(c, o, dets, lanes2, lt, 30.0f, 100, "SIM", cfg, 3.05f, nullptr);
            cv::Mat half;
            cv::resize(img, half, cv::Size(640, 360), 0, 0, cv::INTER_AREA);
            panels.push_back(half);
        }
        cv::Mat strip;
        cv::vconcat(panels, strip);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M2_hud_fcw.png", out_dir.c_str());
        cv::imwrite(fn, strip);
        printf("saved %s\n", fn);
    }

    // ================= M2 座舱鸟瞰: 加速气流(左右背景) =================
    for (int phase = 0; phase < 2; ++phase)
    {
        cv::Mat img(200, 1280, CV_8UC3);
        float tsec = 0.0f;
        for (int i = 0; i < 50; ++i) {
            tsec += 1.0f / 30.0f;
            CvCanvas c(img);
            Output o;
            o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
            o.speed = phase == 0 ? (40.0f + i * 0.6f) : 64.0f;
            o.accel = phase == 0 ? 18.0f : 0.0f;
            o.accel_ui = (phase == 0);
            o.zebra = true; o.zebra_dist = 10.0f;
            o.speed_limit = 40;
            render_cockpit(c, o, m2, lanes2, lt, 30.0f, 100, "SIM", cfg, tsec,
                           {}, -1, false, false);
        }
        cv::Mat big = zoom_map(img);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M2_cockpit_%s.png", out_dir.c_str(),
                 phase == 0 ? "accel" : "cruise");
        bool ok = cv::imwrite(fn, big);
        printf("%s %s\n", ok ? "saved" : "FAIL ", fn);
        if (phase == 0) {          // 全宽版: 右侧状态文字 "加速中" 可见
            snprintf(fn, sizeof(fn), "%s/preview_M2_state_accel.png", out_dir.c_str());
            ok = cv::imwrite(fn, img);
            printf("%s %s\n", ok ? "saved" : "FAIL ", fn);
        }
    }
    // 气流方向三选一: 独立进程 + 环境变量 ADAS_M2_FLOW 指定斜率
    if (argc > 3 && std::string(argv[2]) == "flow")
    {
        cv::Mat img(200, 1280, CV_8UC3);
        float tsec = 0.0f;
        for (int i = 0; i < 50; ++i) {
            tsec += 1.0f / 30.0f;
            CvCanvas c(img);
            Output o;
            o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
            o.speed = 40.0f + i * 0.6f; o.accel = 18.0f; o.accel_ui = true;
            o.zebra = true; o.zebra_dist = 10.0f;
            o.speed_limit = 40;
            render_cockpit(c, o, m2, lanes2, lt, 30.0f, 100, "SIM", cfg, tsec,
                           {}, -1, false, false);
        }
        cv::Mat big = zoom_map(img);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M2_%s.png", out_dir.c_str(), argv[3]);
        bool ok = cv::imwrite(fn, big);
        printf("%s %s\n", ok ? "saved" : "FAIL ", fn);
        return 0;
    }

    // ================= M3 右列 (斑马线 + 图标) =================
    {
        cv::Mat img(360, 640, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
        o.zebra = true; o.zebra_dist = 8.0f;
        render_map_fwd(c, o, bv, lanes1, lt, {}, cal, 3.0f, 640, 360);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M3_right.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ================= M3 右列 后区带: 合成后车(近/中/远) 位置梯度 =================
    {
        cv::Mat img(360, 640, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
        std::vector<DetBox> rear;
        { DetBox d; d.x = 360; d.y = 240; d.w = 80; d.h = 60; d.cat = 0; d.coco = 2; d.conf = 0.85f; d.label = "car"; rear.push_back(d); }  // 框底300 -> 约2.5m
        { DetBox d; d.x = 300; d.y = 225; d.w = 55; d.h = 25; d.cat = 0; d.coco = 2; d.conf = 0.80f; d.label = "car"; rear.push_back(d); }  // 框底250 -> 约3.8m
        { DetBox d; d.x = 420; d.y = 188; d.w = 36; d.h = 12; d.cat = 0; d.coco = 2; d.conf = 0.75f; d.label = "car"; rear.push_back(d); }  // 框底200 -> 约7.7m
        render_map_fwd(c, o, {}, {}, lt, rear, cal, 3.0f, 640, 360);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M3_rear.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ================= M2 座舱俯视: 三灯逐框 (左红/中红/右绿, 与实拍一致) =================
    {
        cv::Mat img(200, 1280, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DECEL; o.ego_lane = 2; o.arrow = AR_STRAIGHT; o.speed = 30.0f;
        o.tl_color = TL_RED;
        std::vector<DetBox> tlb = m2;
        { DetBox d; d.x = 405; d.y = 80; d.w = 30; d.h = 70; d.cat = 4; d.tl_state = 1; tlb.push_back(d); }
        { DetBox d; d.x = 625; d.y = 80; d.w = 30; d.h = 70; d.cat = 4; d.tl_state = 1; tlb.push_back(d); }
        { DetBox d; d.x = 845; d.y = 80; d.w = 30; d.h = 70; d.cat = 4; d.tl_state = 2; tlb.push_back(d); }
        render_cockpit(c, o, tlb, lanes2, lt, 30.0f, 100, "SIM", cfg, 3.0f, {}, -1, false, false);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M2_cockpit_tl3.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ================= M3 右列: 红绿灯场景 (车道1 -> 实线红 + 三灯位 + 居中平移) =================
    {
        cv::Mat img(360, 640, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DECEL; o.ego_lane = 1; o.arrow = AR_STRAIGHT;
        o.tl_color = TL_RED;                       // 已确认红灯 -> 实线锁存
        std::vector<DetBox> tlb;
        { DetBox d; d.x = 90;  d.y = 60; d.w = 26; d.h = 40; d.cat = 4; d.tl_state = 1; d.label = "red"; tlb.push_back(d); }
        { DetBox d; d.x = 300; d.y = 60; d.w = 26; d.h = 40; d.cat = 4; d.tl_state = 2; d.label = "grn"; tlb.push_back(d); }
        { DetBox d; d.x = 520; d.y = 60; d.w = 26; d.h = 40; d.cat = 4; d.tl_state = 2; d.label = "grn"; tlb.push_back(d); }
        float tsec = 0.0f;
        for (int i = 0; i < 60; ++i) { tsec += 1.0f / 30.0f; render_map_fwd(c, o, tlb, lanes1, lt, {}, cal, tsec, 640, 360); }
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M3_right_lane1_tl.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ============ M3 右列: 车道1 + 正前方目标 (回归: 应画在1道=自车正上方, 不再跑中间道) ============
    {
        cv::Mat img(360, 640, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DRIVE; o.ego_lane = 1; o.arrow = AR_STRAIGHT;
        std::vector<DetBox> dv;
        { DetBox d; d.x = 290; d.y = 200; d.w = 60; d.h = 60; d.cat = 0; d.coco = 2; d.conf = 0.9f; d.label = "car"; dv.push_back(d); }  // 图像正前方 (640宽图的中心)
        float tsec = 0.0f;
        for (int i = 0; i < 60; ++i) { tsec += 1.0f / 30.0f; render_map_fwd(c, o, dv, lanes1, lt, {}, cal, tsec, 640, 360); }
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_M3_lane1_obj_center.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ============ 3D: 车道1 + 正前方目标 (回归: 目标应在自车正前方) ============
    {
        cv::Mat img(720, 1280, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DRIVE; o.ego_lane = 1; o.arrow = AR_STRAIGHT; o.speed = 40.0f;
        std::vector<DetBox> dv;
        { DetBox d; d.x = 290; d.y = 200; d.w = 60; d.h = 60; d.cat = 0; d.coco = 2; d.conf = 0.9f; dv.push_back(d); }  // 图像正前方 (640宽图的中心)
        float tsec = 0.0f;
        for (int i = 0; i < 90; ++i) { tsec += 1.0f / 30.0f; render_chase(c, o, dv, {}, {}, {}, lt, cal, tsec, 1.0f, 640, 360); }
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_3D_lane1_obj_center.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ================= 3D: 红绿灯场景 (车道3 -> 实线 + 三灯位 + 相机跟随居中) =================
    {
        cv::Mat img(720, 1280, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DECEL; o.ego_lane = 3; o.arrow = AR_STRAIGHT; o.speed = 20.0f;
        o.tl_color = TL_GREEN;
        std::vector<DetBox> tlb;
        { DetBox d; d.x = 300; d.y = 60; d.w = 26; d.h = 40; d.cat = 4; d.tl_state = 1; tlb.push_back(d); }
        { DetBox d; d.x = 313; d.y = 60; d.w = 26; d.h = 40; d.cat = 4; d.tl_state = 2; tlb.push_back(d); }
        float tsec = 0.0f;
        for (int i = 0; i < 90; ++i) { tsec += 1.0f / 30.0f; render_chase(c, o, tlb, {}, {}, {}, lt, cal, tsec, 1.0f, 640, 360); }
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_3D_lane3_tl.png", out_dir.c_str());
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }

    // ================= 3D 追视: 斑马线逼近序列 =================
    {
        std::vector<cv::Mat> panels;
        const float ds[3] = { 12.0f, 5.0f, 1.5f };
        float tsec = 0.0f;
        for (int k = 0; k < 3; ++k) {
            cv::Mat img(720, 1280, CV_8UC3);
            CvCanvas c(img);
            Output o;
            o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
            o.speed = 40.0f; o.accel = 0.0f;
            o.zebra = true; o.zebra_dist = ds[k];
            for (int i = 0; i < 12; ++i) {          // 让斑马线淡入稳定
                tsec += 1.0f / 30.0f;
                render_chase(c, o, bv, {}, {}, {}, lt, cal, tsec, 1.0f, 640, 360);
            }
            cv::Mat half;
            cv::resize(img, half, cv::Size(640, 360), 0, 0, cv::INTER_AREA);
            panels.push_back(half);
        }
        cv::Mat strip;
        cv::hconcat(panels, strip);
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_3D_zebra.png", out_dir.c_str());
        bool ok = cv::imwrite(fn, strip);
        printf("%s %s\n", ok ? "saved" : "FAIL ", fn);
    }

    // ================= 3D 追视: 加速气流(左右) / 匀速无气流 =================
    for (int phase = 0; phase < 2; ++phase)
    {
        cv::Mat img(720, 1280, CV_8UC3);
        CvCanvas c(img);
        Output o;
        o.state = S_DRIVE; o.ego_lane = 2; o.arrow = AR_STRAIGHT;
        o.zebra = true; o.zebra_dist = 14.0f;
        float tsec = 0.0f;
        for (int i = 0; i < 70; ++i) {
            tsec += 1.0f / 30.0f;
            o.speed = phase == 0 ? (40.0f + i * 0.45f) : 68.0f;
            o.accel = phase == 0 ? 15.0f : 0.0f;
            o.accel_ui = (phase == 0);
            render_chase(c, o, bv, {}, {}, {}, lt, cal, tsec, 1.0f, 640, 360);
        }
        char fn[512];
        snprintf(fn, sizeof(fn), "%s/preview_3D_%s.png", out_dir.c_str(),
                 phase == 0 ? "accel" : "cruise");
        cv::imwrite(fn, img);
        printf("saved %s\n", fn);
    }
    printf("PREVIEW_DONE\n");
    return 0;
}
