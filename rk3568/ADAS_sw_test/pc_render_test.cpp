//==============================================================================
// pc_render_test.cpp : PC/WSL 渲染自测程序 (OpenCV 画布 + SimPerception)
//------------------------------------------------------------------------------
// 用法:
//   ./pc_render_test [--video path] [--out dir] [--frames N] [--auto]
//   --video   : 用视频文件做背景 (否则绘制合成道路背景)
//   --out     : 保存 PNG 帧到目录 (无显示环境用, 完成后退�?
//   --frames  : 保存/运行帧数上限 (默认 720)
//   --auto    : 场景时间线自动产生驾驶意�?(无键盘排�?
// 键盘: 1/2/3 换车�? �?�?a/d) 转向  �?w) 行驶  空格 停止  q 退�?//==============================================================================
#include "adas_state.h"
#include "adas_canvas_cv.h"
#include "adas_cockpit.h"
#include "adas_perception.h"
#include "frame_source.h"

#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstdio>
#include <cstring>

using namespace adas;

//------------------------------------------------------------------------------
// 合成道路背景 (无视频时)
//------------------------------------------------------------------------------
static void draw_bg(cv::Mat& m, float t)
{
    const int W = m.cols, H = m.rows;
    // 天空渐变
    for (int y = 0; y < 240; y++)
    {
        float k = y / 240.0f;
        uint8_t b = (uint8_t)(150 + 60 * k);
        uint8_t g = (uint8_t)(120 + 80 * k);
        uint8_t r = (uint8_t)(60 + 140 * k);
        cv::line(m, cv::Point(0, y), cv::Point(W - 1, y), cv::Scalar(b, g, r));
    }
    // 地面
    cv::rectangle(m, cv::Rect(0, 240, W, H - 240), cv::Scalar(80, 95, 75), -1);
    // 路面
    cv::Point road[4] = { { 400, H }, { 880, H }, { 660, 240 }, { 620, 240 } };
    cv::fillConvexPoly(m, road, 4, cv::Scalar(95, 95, 100));
    // 路边
    cv::line(m, cv::Point(400, H), cv::Point(620, 240), cv::Scalar(230, 230, 230), 3);
    cv::line(m, cv::Point(880, H), cv::Point(660, 240), cv::Scalar(230, 230, 230), 3);
    // 中线 (虚线, 随时间滚�?
    float off = fmodf(t * 160.0f, 44.0f);
    for (float y = 240.0f + off; y < H; y += 44.0f)
    {
        float k = (y - 240.0f) / (H - 240.0f);
        float x1 = 640.0f - 20.0f * (1.0f - k);
        float x2 = 640.0f + 20.0f * (1.0f - k);
        float d = y + 18.0f;
        if (d > H) d = H;
        float k2 = (d - 240.0f) / (H - 240.0f);
        float x3 = 640.0f - 20.0f * (1.0f - k2);
        float x4 = 640.0f + 20.0f * (1.0f - k2);
        cv::line(m, cv::Point((int)x1, (int)y), cv::Point((int)x3, (int)d), cv::Scalar(235, 235, 235), 3);
        (void)x2; (void)x4;
    }
    // 太阳
    cv::circle(m, cv::Point(1080, 90), 42, cv::Scalar(60, 200, 255), -1);
    cv::circle(m, cv::Point(1080, 90), 54, cv::Scalar(60, 200, 255), 2);
}

//------------------------------------------------------------------------------
// 按键意图 (一次性脉�? 0.25s 内有�?
//------------------------------------------------------------------------------
struct Pulse {
    float t = -1.0f;    // 触发时间 (sim 时间)
    int lane_req = 0;
    int turn_req = 0;
    bool go = false;
    bool stop = false;
    bool reset = false;
    bool accel = false; // x: 模拟油门 (超速演示)
};

static void apply_key(int k, Pulse& pl, float t)
{
    switch (k & 0xFF)
    {
        case '1': pl.t = t; pl.lane_req = 1; break;
        case '2': pl.t = t; pl.lane_req = 2; break;
        case '3': pl.t = t; pl.lane_req = 3; break;
        case 'a': case 0x51: pl.t = t; pl.turn_req = 1; break;
        case 'd': case 0x53: pl.t = t; pl.turn_req = 2; break;
        case 'w': case 0x52: pl.t = t; pl.go = true; break;
        case ' ': pl.t = t; pl.stop = true; break;
        case 'r': pl.t = t; pl.reset = true; break;              // 归正
        case 'x': pl.t = t; pl.accel = true; break;              // 模拟油门
        default: break;
    }
}

static Intent build_intent(Pulse& pl, float t)
{
    Intent it;
    if (t - pl.t < 0.25f && pl.t >= 0.0f)
    {
        it.lane_req = pl.lane_req;
        it.turn_req = pl.turn_req;
        it.go_cmd = pl.go;
        it.stop_cmd = pl.stop;
        it.reset_cmd = pl.reset;
        it.accel_cmd = pl.accel;
    }
    else
    {
        pl.lane_req = 0; pl.turn_req = 0; pl.go = false; pl.stop = false; pl.reset = false;
        pl.accel = false;
    }
    return it;
}

int main(int argc, char** argv)
{
    std::string video_path, out_dir;
    bool auto_mode = false;
    bool force_dbg = false;
    int frame_limit = 720;

    for (int i = 1; i < argc; i++)
    {
        if (strcmp(argv[i], "--video") == 0 && i + 1 < argc) video_path = argv[++i];
        else if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) out_dir = argv[++i];
        else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) frame_limit = atoi(argv[++i]);
        else if (strcmp(argv[i], "--auto") == 0) auto_mode = true;
        else if (strcmp(argv[i], "--dbg") == 0) force_dbg = true;
    }

    // ---- 背景�?----
    FrameSource* src = nullptr;
    if (!video_path.empty())
    {
        src = new VideoSource(video_path);
        if (!src->open()) { delete src; src = nullptr; }
    }

    // ---- 组件 ----
    StateMachine sm;
    SimPerception sim;
    HudCfg cfg;
    cfg.chinese = false;   // Cv 画布不支持中�?
    const int W = 1280, H = 720, CH = 200;
    cv::Mat canvas(H + CH, W, CV_8UC3);
    cv::Mat bg(H, W, CV_8UC3);
    cv::Mat bgTmp;

    sim.start();
    if (!out_dir.empty())
    {
        std::string mk = "mkdir -p \"" + out_dir + "\"";
        system(mk.c_str());
    }

    Pulse pl;
    int fi = 0;            // FPS 计数
    int tot = 0;           // 总帧�?(上限判断)
    int last_lane = 2;     // 当前模拟车道 (按车道选红绿灯)
    bool show_dbg = force_dbg; // D 键调�?HUD
    float fps = 0;
    auto ws = std::chrono::steady_clock::now();
    auto last = ws;
    float sim_t = 0.0f;

    printf("pc_render_test: auto=%d frames=%d\n", auto_mode ? 1 : 0, frame_limit);

    while (tot < frame_limit)
    {
        PerceptionResult pr;
        if (!sim.get(pr)) break;
        sim_t = sim.timeSec();

        // ---- 背景 ----
        if (src && src->read(bgTmp) && !bgTmp.empty())
            bg = bgTmp;
        else
            draw_bg(bg, sim_t);
        bg.copyTo(canvas(cv::Rect(0, 0, W, H)));

        // ---- 状态机 (固定 sim dt, 与时间线严格同步) ----
        auto now = std::chrono::steady_clock::now();
        float rdt = std::chrono::duration_cast<std::chrono::microseconds>(now - last).count() / 1e6f;
        last = now;
        if (rdt <= 0 || rdt > 0.1f) rdt = 1.0f / 30.0f;

        Intent it = auto_mode ? sim.autoIntent() : build_intent(pl, sim_t);
        // 按当前模拟车道选红绿灯 (sim 三灯同排; 自车 x 取两内车道线近端中点)
        Percept p = pr.percept;
        float self_cx = -1.0f;
        if (pr.lanes.size() > 2 && pr.lanes[1].size() > 1 && pr.lanes[2].size() > 1)
            self_cx = (pr.lanes[1].back().x + pr.lanes[2].back().x) * 0.5f;
        int pick = -1;
        p.tl_color = select_tl_color(pr.tl_boxes, last_lane, self_cx, &pick);
        Output o = sm.tick(1.0f / 30.0f, p, it);
        last_lane = o.ego_lane;
        // 高亮观察�?+ 调试 HUD
        DebugHud dbg;
        if (pick >= 0)
        {
            for (auto& b : pr.dets)
            {
                if (b.cat == 4 &&
                    fabsf(b.x + b.w * 0.5f - pr.tl_boxes[pick].cx) < 12.0f &&
                    fabsf(b.y + b.h * 0.5f - pr.tl_boxes[pick].cy) < 12.0f)
                    b.tl_active = true;
            }
        }
        dbg.visible = show_dbg;
        dbg.tl_boxes = pr.tl_boxes;
        dbg.tl_pick = pick;
        dbg.tl_cand = o.tl_cand;
        dbg.tl_cnt = o.tl_cnt;
        dbg.tl_color = o.tl_color;
        dbg.tl_need = o.tl_need;
        dbg.obs_bottom = p.obs_bottom;
        dbg.obs_H = p.obs_H;
        dbg.obs_dhdt = p.obs_dhdt;
        dbg.obs_has = (p.obs_H > 0.02f);
        dbg.obs_level = o.obs_level;
        for (const auto& b : pr.dets) if (b.cat == 6) dbg.sl_obs_n++;
        dbg.front_dhdt = p.front_dhdt;
        dbg.front_H = p.front_H;
        dbg.front_bottom = p.front_bottom;
        dbg.front_has = (p.front_H > 0.005f);
        dbg.front_intrude = p.front_intrude;
        dbg.front_strict = p.front_strict;
        dbg.ped_dhdt = p.ped_dhdt;
        dbg.ped_H = p.ped_H;
        dbg.ped_bottom = p.ped_bottom;
        dbg.ped_has = (p.ped_H > 0.02f);
        dbg.side_veh[0] = p.side_veh[0];
        dbg.side_veh[1] = p.side_veh[1];
        dbg.lane_type[0] = p.lane_type[0];
        dbg.lane_type[1] = p.lane_type[1];
        dbg.lane_has = p.has_lanes;
        dbg.ego_lane = last_lane;
        dbg.state = o.state;

        // ---- 渲染 ----
        {
            cv::Mat roi = canvas(cv::Rect(0, 0, W, H));
            CvCanvas cvh(roi);
            render_video_hud(cvh, o, pr.dets, pr.lanes, pr.percept.lane_type,
                             fps, tot, src ? src->name() : "SIM", cfg, sim_t, &dbg);
        }
        {
            cv::Mat roi = canvas(cv::Rect(0, H, W, CH));
            CvCanvas cvc(roi);
            render_cockpit(cvc, o, pr.dets, pr.lanes, pr.percept.lane_type,
                           fps, tot, src ? src->name() : "SIM", cfg, sim_t,
                           pr.tl_boxes, pick, pr.percept.side_veh[0],
                           pr.percept.side_veh[1]);
        }

        // ---- FPS ----
        fi++;
        tot++;
        {   // 状态迁移日志 (回归用: 核对斑马线/障碍物/刹停/恢复时序)
            static int last_st = -1, last_al = -1;
            if (o.state != last_st || o.alarm != last_al)
            {
                printf("[state] t=%5.2f st=%2d alarm=%d v=%6.2f\n", sim_t, o.state, o.alarm, o.speed);
                last_st = o.state; last_al = o.alarm;
            }
        }
        auto nf = std::chrono::steady_clock::now();
        double el = std::chrono::duration_cast<std::chrono::milliseconds>(nf - ws).count() / 1000.0;
        if (el >= 1.0) { fps = (float)(fi / el); fi = 0; ws = nf; }

        // ---- 保存/显示 ----
        if (!out_dir.empty())
        {
            char fn[512];
            snprintf(fn, sizeof(fn), "%s/shot_%04d.png", out_dir.c_str(),
                     (int)(fmodf(sim_t, 24.0f) * 30.0f));
            cv::imwrite(fn, canvas);
        }
        else
        {
            cv::imshow("ADAS_RENDER_TEST", canvas);
            int k = cv::waitKeyEx(1);
            if (k == 'q' || k == 27) break;
            if ((k & 0xFF) == 'd') show_dbg = !show_dbg;
            apply_key(k, pl, sim_t);
        }
    }

    if (src) { src->close(); delete src; }
    printf("done: %d frames, sim_t=%.1f\n", (int)(sim_t * 30.0f), sim_t);
    return 0;
}
