//==============================================================================
// adas_perception.cpp : SimPerception 实现 (PC 自测用)
//==============================================================================
#include "adas_perception.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace adas {

SimPerception::SimPerception()
{
    cur_.percept = Percept();
    cur_.lanes.resize(4);
}

void SimPerception::start() { running_ = true; }
void SimPerception::stop() { running_ = false; }

// 灯色时间窗 (0..24s): 返回该时刻某车道灯颜色
//  - 三灯同排: 左(车道1)/中(车道2)/右(车道3)
//  - [2.5,3.2) 全黄 -> 验证黄灯减速预停
//  - [3.2,6.2) 全红 -> 红灯停车
//  - [12.6,14.6) 最左灯红(车道1红灯), 其余绿 -> 验证切到左转道只看最左灯
//    (变道从 12.1 开始 + turn_dur 2.0s -> 14.1 进入车道1, 窗口留到 14.6)
static int sim_lamp_color(float tc, int lane_idx /*0左 1中 2右*/)
{
    if (tc >= 2.5f && tc < 3.2f) return 3;              // 黄
    if (tc >= 3.2f && tc < 6.2f) return 1;              // 红
    if (tc >= 12.6f && tc < 14.6f && lane_idx == 0) return 1;  // 左灯红
    return 2;                                           // 绿
}

void SimPerception::build(float dt)
{
    Percept& p = cur_.percept;
    std::vector<DetBox>& dets = cur_.dets;
    std::vector<TlBox>& tl = cur_.tl_boxes;
    dets.clear();
    tl.clear();

    float tc = fmodf(t_, 24.0f);

    // ---- 车道线 (视频坐标 1280x720) ----
    for (int i = 0; i < 4; i++) cur_.lanes[i].clear();
    float topX[4] = { 560, 600, 680, 720 };
    float botX[4] = { 360, 500, 780, 920 };
    for (int i = 0; i < 4; i++)
    {
        for (int y = 280; y <= 720; y += 22)
        {
            float tt = (y - 240.0f) / 480.0f;
            cur_.lanes[i].push_back({ topX[i] + (botX[i] - topX[i]) * tt, (float)y });
        }
    }

    // ---- 车道线虚实 (灯停车段/车道1红灯段为实线, 其余虚线) ----
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED;
    p.lane_type[1] = LT_DASHED;
    if (tc >= 2.5f && tc < 6.2f) { p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID; }
    if (tc >= 9.0f && tc < 12.0f) { p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_DASHED; }
    if (tc >= 12.6f && tc < 14.6f) { p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID; }

    // ---- 三盏红绿灯 (同一水平带, 不同车道) ----
    // 与视觉 DetBox 一起生成, tl_boxes 供 glue 按车道选灯
    const float lampXs[3] = { 0.30f, 0.50f, 0.70f };
    const char* names[3] = { "LEFT", "MID", "RIGHT" };
    for (int i = 0; i < 3; i++)
    {
        int st = sim_lamp_color(tc, i);
        TlBox b;
        b.cx = lampXs[i] * 1280.0f;
        b.cy = 0.10f * 720.0f;
        b.tl_state = st;
        b.nr = (st == 1) ? 25 : 0;
        b.ng = (st == 2) ? 25 : 0;
        b.ny = (st == 3) ? 25 : 0;
        b.conf = 0.9f;
        tl.push_back(b);

        DetBox d;
        d.x = b.cx - 0.025f * 1280.0f;
        d.y = b.cy - 0.05f * 720.0f;
        d.w = 0.05f * 1280.0f;
        d.h = 0.10f * 720.0f;
        d.cat = 4;
        d.tl_state = st;
        d.conf = 0.9f;
        char lb[48];
        if (st == 1) snprintf(lb, sizeof(lb), "%s RED", names[i]);
        else if (st == 3) snprintf(lb, sizeof(lb), "%s YELLOW", names[i]);
        else snprintf(lb, sizeof(lb), "%s GREEN", names[i]);
        d.label = lb;
        dets.push_back(d);
    }
    p.tl_color = TL_UNKNOWN;   // 由 glue 用 select_tl_color 按车道解析

    // ---- 目标 ----
    std::vector<float> fr;   // 前车
    std::vector<float> pr;   // 行人
    p.side_veh[0] = false;
    p.side_veh[1] = false;

    if (tc >= 15.0f && tc < 18.0f)
    {
        float h;
        if (tc < 15.5f) h = 0.05f + (tc - 15.0f) * 0.20f;        // 正常逼近
        else if (tc < 15.75f) h = 0.15f + (tc - 15.5f) * 0.85f;  // 急逼近 (变率0.85 -> 碰撞特征)
        else if (tc < 17.5f) h = 0.3625f;                        // 静止近距离
        else h = 0.3625f - (tc - 17.5f) * 0.60f;                 // 远离
        if (h < 0.05f) h = 0.05f;
        fr = { 0.44f, 0.35f, 0.12f, h };              // 框中心 0.50 (自车道中央)
        DetBox d;
        d.x = 0.44f * 1280; d.y = 0.35f * 720; d.w = 0.12f * 1280; d.h = h * 720;
        d.cat = 0; d.conf = 0.9f; d.label = "CAR";
        dets.push_back(d);
    }
    if (tc >= 18.0f && tc < 21.0f)
    {
        float h;
        if (tc < 19.2f) h = 0.05f + (tc - 18.0f) * 0.17f;       // 逼近
        else if (tc < 20.0f) h = 0.25f;                          // 静止
        else h = 0.25f - (tc - 20.0f) * 0.30f;                   // 离开
        if (h < 0.05f) h = 0.05f;
        float x = 0.38f + (tc - 18.0f) * 0.08f;                  // 横向靠近车道中央
        pr = { x, 0.55f, 0.06f, h };
        DetBox d;
        d.x = x * 1280; d.y = 0.55f * 720; d.w = 0.06f * 1280; d.h = h * 720;
        d.cat = 2; d.conf = 0.9f; d.label = "PERSON";
        dets.push_back(d);
    }
    if (tc >= 21.0f && tc < 23.0f)
    {
        p.side_veh[1] = true;
        DetBox d;
        d.x = 0.67f * 1280; d.y = 0.45f * 720; d.w = 0.10f * 1280; d.h = 0.20f * 720;
        d.cat = 0; d.conf = 0.85f; d.label = "CAR";
        dets.push_back(d);
    }
    if (tc >= 7.6f && tc < 8.6f)
    {
        // 左侧邻道来车: 俯视图变红 (变道拒绝由单测覆盖, 此处只验证显示)
        p.side_veh[0] = true;
        DetBox d;
        d.x = 466.0f; d.y = 0.45f * 720; d.w = 0.10f * 1280; d.h = 0.20f * 720;
        d.cat = 0; d.conf = 0.85f; d.label = "CAR";
        dets.push_back(d);
    }

    // ---- 追踪 -> 变化率 ----
    front_trk_.update(fr, dt);
    ped_trk_.update(pr, dt);
    p.front_dhdt = front_trk_.hasTarget() ? front_trk_.dHdt() : 0.0f;
    p.front_H = front_trk_.hasTarget() ? front_trk_.H() : 0.0f;
    p.front_bottom = front_trk_.hasTarget() ? front_trk_.bottom() : 0.0f;
    // 碰撞空间闸: 目标中心在自车道带内 (sim 带 [500,780])
    p.front_strict = false;
    p.front_inlane = false;
    p.front_intrude = false;
    p.front_deep = 0.0f;
    if (front_trk_.hasTarget())
    {
        float bl, br; bool lb;
        resolve_lane_band(500.0f, 780.0f, 1280.0f, bl, br, lb);
        float nl = bl / 1280.0f, nr = br / 1280.0f, nlw = (br - bl) / 1280.0f;
        float fxc = front_trk_.x() + 0.5f * front_trk_.w();
        p.front_inlane = (fxc >= nl && fxc <= nr);
        p.front_strict = p.front_inlane;
        float fx0 = front_trk_.x(), fx1 = front_trk_.x() + front_trk_.w();
        classify_band(fx0, fx1, front_trk_.w(), nl, nr, nlw, p.front_intrude, p.front_strict);
        float ovl = std::min(fx1, nr) - std::max(fx0, nl);
        p.front_deep = (ovl > 0.0f && front_trk_.w() > 0.0f) ? ovl / front_trk_.w() : 0.0f;
    }
    p.ped_dhdt = ped_trk_.hasTarget() ? ped_trk_.dHdt() : 0.0f;
    p.ped_H = ped_trk_.hasTarget() ? ped_trk_.H() : 0.0f;
    p.ped_bottom = ped_trk_.hasTarget() ? ped_trk_.bottom() : 0.0f;
    p.ped_strict = ped_trk_.hasTarget();

    // ---- 限速牌锁存注入 (PC 自测用; 板端由 yolo11n_pl + SpeedLatch 产生) ----
    //   默认 60 (>= 巡航 40, 不改变现有速度行为); ADAS_SIM_LIMIT=xx 可覆盖
    static int sim_lim = -1;
    if (sim_lim < 0)
    {
        const char* e = getenv("ADAS_SIM_LIMIT");
        sim_lim = (e && atoi(e) > 0) ? atoi(e) : 60;
    }
    p.speed_limit = (tc >= 0.5f) ? sim_lim : 0;

    // ---- 停车牌 (STOP) 注入: [7.6,8.6) 检出 -> 短暂减速演示 ----
    p.stop_sign = (tc >= 7.6f && tc < 8.6f);
    if (p.stop_sign)
    {
        DetBox d;
        d.x = 0.78f * 1280; d.y = 0.30f * 720;
        d.w = 0.06f * 1280; d.h = 0.16f * 720;
        d.cat = 5; d.conf = 0.88f; d.coco = 11; d.label = "STOP 0.88";
        dets.push_back(d);
    }

    // ---- 斑马线注入: [0.6,2.0) 距离 12m->0m 逼近 -> 状态机跟踪 + 近距减速演示 ----
    if (tc >= 0.6f && tc < 2.0f)
    {
        p.zebra_present = true;
        p.zebra_dist = 12.0f - (tc - 0.6f) * 8.5f;
    }
    else
    {
        p.zebra_present = false;      // 必须复位 (cur_.percept 是持久引用)
        p.zebra_dist = -1.0f;
    }

    // ---- 障碍物 (锥桶/水马) 注入: [11.0,12.5) 自车道内 -> 变红 + 刹停; 离开自动恢复 ----
    //   空窗段 (停车牌 9.2 结束, 前车 15.6 开始), 完整展示"报警->刹停->自动恢复"链路
    if (tc >= 11.0f && tc < 12.5f)
    {
        DetBox c1;
        c1.x = 0.455f * 1280; c1.y = 0.615f * 720; c1.w = 0.035f * 1280; c1.h = 0.085f * 720;
        c1.cat = 6; c1.coco = 11; c1.conf = 0.82f; c1.label = "cone 0.82";
        c1.danger = true;
        dets.push_back(c1);
        DetBox c2;
        c2.x = 0.492f * 1280; c2.y = 0.555f * 720; c2.w = 0.028f * 1280; c2.h = 0.060f * 720;
        c2.cat = 6; c2.coco = 11; c2.conf = 0.74f; c2.label = "cone 0.74";
        dets.push_back(c2);
        DetBox w1;
        w1.x = 0.560f * 1280; w1.y = 0.600f * 720; w1.w = 0.10f * 1280; w1.h = 0.055f * 720;
        w1.cat = 6; w1.coco = 12; w1.conf = 0.78f; w1.label = "water 0.78";
        dets.push_back(w1);
        p.obs_bottom = 0.55f;     // 逼近特征演示(框高+变化率) -> 报警级 (板端由追踪器算变化率)
        p.obs_H = 0.12f;
        p.obs_dhdt = 0.6f;
    }
    else
    {
        p.obs_bottom = 0.0f;      // 复位 (障碍物离开 -> 状态机消失确认后自动恢复)
        p.obs_H = 0.0f;
        p.obs_dhdt = 0.0f;
    }

    // ---- 3D 形体演示 (ADAS_SIM_KINDS=1): 摩托/自行车/卡车/轿车 各一个 ----
    static int kinds = -1;
    if (kinds < 0) kinds = (getenv("ADAS_SIM_KINDS") != nullptr) ? 1 : 0;
    if (kinds)
    {
        struct K { int coco, cat; float x, y, w, h; const char* lb; };
        const K ks[4] = {
            // 按"针孔距离"摆位: 框底行 -> 距离 (5~10 米, 左侧摩托/右侧自行车/中前轿车/右前卡车)
            { 3, 0,  0.156f, 0.470f, 0.09f, 0.130f, "motorbike" },   // 底0.60 -> 5.8m 左
            { 1, 1,  0.812f, 0.475f, 0.07f, 0.100f, "bicycle"   },   // 底0.575 -> 6.8m 右
            { 2, 0,  0.500f, 0.430f, 0.10f, 0.120f, "car"       },   // 底0.55 -> 8.1m 中
            { 7, 0,  0.875f, 0.400f, 0.12f, 0.120f, "truck"     },   // 底0.52 -> 10.5m 右前
        };
        for (int i = 0; i < 4; i++)
        {
            DetBox d;
            d.x = ks[i].x * 1280; d.y = ks[i].y * 720;
            d.w = ks[i].w * 1280; d.h = ks[i].h * 720;
            d.cat = ks[i].cat; d.coco = ks[i].coco; d.conf = 0.9f;
            d.label = ks[i].lb;
            dets.push_back(d);
        }
    }
}

bool SimPerception::get(PerceptionResult& out)
{
    if (!running_) return false;
    float dt = 1.0f / 30.0f;
    t_ += dt;
    build(dt);
    out = cur_;
    return true;
}

Intent SimPerception::autoIntent() const
{
    Intent it;
    float tc = fmodf(t_, 24.0f);
    if (tc >= 6.2f && tc < 6.8f) it.go_cmd = true;              // 红灯停后变绿恢复
    else if (tc >= 9.1f && tc < 9.5f) it.turn_req = 1;          // 实线左转申请 (拒变)
    else if (tc >= 12.1f && tc < 12.5f) it.turn_req = 1;        // 虚线左转 (进入车道1)
    else if (tc >= 14.65f && tc < 15.0f) it.go_cmd = true;     // 车道1红灯停后恢复 (灯 14.6 转绿)
    else if (tc >= 17.6f && tc < 18.0f) it.go_cmd = true;       // 前车远离后恢复
    else if (tc >= 20.6f && tc < 21.0f) it.go_cmd = true;       // 行人离开后恢复
    else if (tc >= 21.2f && tc < 21.6f) it.turn_req = 2;        // 侧方车存在时右转
    // 超速演示(可选): ADAS_SIM_THROTTLE=1 -> [0.6,3) 模拟按住 Shift 加速 (配合 ADAS_SIM_LIMIT)
    static int thr = -1;
    if (thr < 0) thr = (getenv("ADAS_SIM_THROTTLE") != nullptr) ? 1 : 0;
    if (thr && tc >= 0.6f && tc < 5.0f) it.accel_cmd = true;
    return it;
}

} // namespace adas
