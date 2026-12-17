//==============================================================================
// test_state.cpp : adas_state 状态机单元测试 (PC/WSL 运行, 无外部依赖)
// 编译: g++ -std=c++17 -O2 test_state.cpp adas_state.cpp -o test_state -lm
//==============================================================================
#include "adas_state.h"
#include "veh_link.h"
#include <cstdio>
#include <cmath>
#include <cstring>

using namespace adas;

static int g_pass = 0, g_fail = 0;
#define CHECK(cond, msg) do { \
    if (cond) g_pass++; \
    else { g_fail++; printf("  [FAIL] %s  (line %d)\n", msg, __LINE__); } \
} while (0)

// 以固定 dt 连续 tick n 帧
static Output run(StateMachine& sm, Percept& p, Intent& it, float dt, int n)
{
    Output o;
    for (int i = 0; i < n; i++) o = sm.tick(dt, p, it);
    return o;
}

static void test_tracker()
{
    printf("== test_tracker ==\n");
    TargetTracker t;
    std::vector<float> r = { 0.40f, 0.30f, 0.10f, 0.10f };
    t.update(r, 0.1f);
    CHECK(t.hasTarget(), "tracker should have target after first frame");
    r[3] = 0.12f;                       // 框变大 (接近)
    t.update(r, 0.1f);
    CHECK(t.dHdt() > 0.05f, "box growing -> dHdt positive");
    CHECK(!t.retreating(), "growing box is not retreating");
    r[3] = 0.09f;                       // 框变小 (远离)
    t.update(r, 0.1f);
    CHECK(t.retreating(), "shrinking box -> retreating");
    CHECK(t.dHdt() < 0.0f, "shrinking box -> dHdt negative");
    t.update({}, 0.1f);                 // 目标消失
    t.update({}, 0.1f);
    CHECK(!t.hasTarget(), "no rect -> no target");
}

static void test_red_light_flow()
{
    printf("== test_red_light_flow ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;

    // 先正常行驶 2s 到达巡航
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    Output o = run(sm, p, it, dt, 60);
    CHECK(o.state == S_DRIVE, "driving with green light");
    CHECK(o.arrow == AR_STRAIGHT, "lane2 -> straight arrow");
    CHECK(o.speed > 30.0f, "speed reaches cruise");

    // 红灯 + 实线 -> 减速 -> 停车
    p.tl_color = TL_RED;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
    o = run(sm, p, it, dt, 40);   // 1.0s确认(31帧) + 数帧减速
    CHECK(o.state == S_DECEL, "red+solid -> DECEL");
    CHECK(o.brake_light, "decel -> brake light on");
    o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_RED_STOP, "decel to 0 -> RED_STOP");
    CHECK(o.speed <= 0.01f, "speed zero");
    CHECK(o.arrow == AR_NONE, "stopped -> no arrow");

    // 变绿 -> 自动恢复行驶 (不用按键)
    p.tl_color = TL_GREEN;
    o = run(sm, p, it, dt, 40);   // 1.0s确认绿灯
    CHECK(o.state == S_DRIVE, "green -> auto DRIVE");
    CHECK(!o.brake_light, "green -> brake light off");
    CHECK(o.arrow == AR_STRAIGHT, "auto resumed -> straight arrow");
}

static void test_red_light_run()
{
    printf("== test_red_light_run ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_RED;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_DASHED;
    Output o = run(sm, p, it, dt, 80);   // 减速到停
    CHECK(o.state == S_RED_STOP, "stopped at red");

    it.go_cmd = true;                     // 红灯强制行驶
    o = run(sm, p, it, dt, 5);
    CHECK(o.state == S_SIGNAL_RUN, "forced drive -> SIGNAL_RUN");
    CHECK(o.alarm == AL_RED_LIGHT_RUN, "red light run alarm");
    o = run(sm, p, it, dt, 30);
    CHECK(o.speed > 5.0f, "forced -> speed rises");

    it.go_cmd = false;                    // 松开 -> 减速停车
    o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_RED_STOP, "release -> back to RED_STOP");
    CHECK(o.alarm == AL_NONE, "alarm cleared after stop");
}

static void test_solid_reject()
{
    printf("== test_solid_reject ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 30);

    it.turn_req = 1;                      // 左侧实线, 申请左转
    Output o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_BLOCKED, "solid left -> BLOCKED");
    CHECK(o.alarm == AL_SOLID_LINE, "solid line alarm");
    CHECK(o.arrow == AR_STRAIGHT, "real behavior is straight, NOT left");
    CHECK(o.ego_lane == 2, "lane unchanged");
    it.turn_req = 0;
    o = run(sm, p, it, dt, 70);
    CHECK(o.state == S_DRIVE, "alarm timeout -> DRIVE");
    CHECK(o.alarm == AL_NONE, "alarm cleared");
}

static void test_dashed_turn()
{
    printf("== test_dashed_turn ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 30);

    it.turn_req = 1;
    Output o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_TURN_L, "dashed left -> TURN_L");
    CHECK(o.arrow == AR_LEFT, "turn left arrow");
    it.turn_req = 0;   // 申请已消费 (UI 层一次性触发)
    bool saw_blink = false;
    for (int i = 0; i < 130; i++) { o = sm.tick(dt, p, it); if (o.turn_sig[0]) saw_blink = true; }   // turn_dur=3.0s
    CHECK(saw_blink, "left turn signal blinks");
    sm.on_lane_event(1, 0, 1);                        // M0 变道完成
    o = sm.tick(dt, p, it);
    CHECK(o.state == S_DRIVE, "turn completes -> DRIVE");
    CHECK(o.ego_lane == 1, "lane moved to 1");
    CHECK(o.arrow == AR_STRAIGHT, "after turn: back to straight (normal driving)");
}

static void test_direct_lane_switch()
{
    printf("== test_direct_lane_switch ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;   // 实线也不影响直接换
    run(sm, p, it, dt, 30);

    it.lane_req = 1;
    Output o = run(sm, p, it, dt, 2);
    CHECK(o.ego_lane == 1, "key 1 -> lane 1 direct");
    CHECK(o.arrow == AR_LEFT, "lane1 -> left arrow");
    CHECK(o.state == S_DRIVE, "no legality check, stays DRIVE");
    it.lane_req = 3;
    o = run(sm, p, it, dt, 2);
    CHECK(o.ego_lane == 3, "key 3 -> lane 3 direct");
    CHECK(o.arrow == AR_RIGHT, "lane3 -> right arrow");
    it.lane_req = 0;
}

static void test_ped_brake()
{
    printf("== test_ped_brake ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    p.ped_H = 0.25f;
    p.ped_bottom = 0.65f;                 // 低于 70% 门槛: 不算"过近"
    p.ped_dhdt = 0.20f;                   // 行人快速逼近
    p.ped_strict = true;
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "ped at 0.65 (<0.70) NOT too-close");
    p.ped_bottom = 0.75f;                 // 过 70% 门槛 -> 过近急刹
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_PED_BRAKE, "ped at 0.75 (>=0.70) -> PED_BRAKE");
    CHECK(o.alarm == AL_PED, "ped alarm");
    CHECK(o.brake_light, "brake light");

    o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_STOP, "stopped -> S_STOP");
    CHECK(o.alarm == AL_PED, "ped still there -> alarm stays while stopped");

    // 行人远离
    p.ped_dhdt = -0.05f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.alarm == AL_NONE, "ped leaves -> alarm off");
    CHECK(o.state == S_STOP, "still stopped, waiting resume");
    it.go_cmd = true;
    o = run(sm, p, it, dt, 5);
    CHECK(o.state == S_DRIVE, "up key -> resume");
    it.go_cmd = false;
}

static void test_danger_hysteresis()
{
    printf("== test_danger_hysteresis ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 行人持续确认 4 帧 -> 触发; 之后不再危险但没远离 -> 刹车持有防闪烁
    p.ped_H = 0.25f;
    p.ped_bottom = 0.90f;
    p.ped_dhdt = 0.2f;
    p.ped_strict = true;
    Output o = run(sm, p, it, dt, 4);     // 持续 4 帧确认
    CHECK(o.state == S_PED_BRAKE, "sustained ped -> brake");
    p.ped_dhdt = 0.0f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_PED_BRAKE, "brake held short time");

    // 目标远离 -> 立即取消
    p.ped_dhdt = -0.03f;
    o = run(sm, p, it, dt, 6);
    CHECK(o.state == S_DRIVE, "retreat -> cancel immediately");
}

static void test_fcw()
{
    printf("== test_fcw ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    p.front_H = 0.25f;
    p.front_bottom = 0.68f;
    p.front_dhdt = 1.0f;                  // 碰撞特征: 框高大 + 变率大
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_FCW_BRAKE, "front approaching -> FCW_BRAKE");
    CHECK(o.alarm == AL_FCW, "fcw alarm");

    p.front_dhdt = 0.005f;                // 前车几乎不动 (不再增长)
    o = run(sm, p, it, dt, 45);           // 危险解除 + 刹车持有(~1s)结束
    if (o.state == S_STOP)               // 持有期可能刹停 -> ↑ 恢复
    {
        it.go_cmd = true;
        o = run(sm, p, it, dt, 3);
        it.go_cmd = false;
    }
    CHECK(o.state == S_DRIVE, "front stable -> resume drive");
}

static void test_side_warn()
{
    printf("== test_side_warn ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 30);

    p.side_veh[1] = true;                 // 右侧有车
    it.turn_req = 2;                      // 申请右转
    Output o = run(sm, p, it, dt, 5);
    CHECK(o.state == S_SIDE_WARN, "right vehicle -> SIDE_WARN");
    CHECK(o.alarm == AL_SIDE, "side alarm");
    CHECK(o.arrow == AR_STRAIGHT, "rejected -> straight");
    CHECK(o.ego_lane == 2, "no lane change");
    it.turn_req = 0;
    o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_DRIVE, "side warn timeout -> DRIVE");
}

static void test_side_warn_left()
{
    printf("== test_side_warn_left (左侧有车拒变道) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 30);

    p.side_veh[0] = true;                 // 左侧有车
    it.turn_req = 1;                      // 申请左转
    Output o = run(sm, p, it, dt, 5);
    CHECK(o.state == S_SIDE_WARN, "left vehicle -> SIDE_WARN");
    CHECK(o.alarm == AL_SIDE, "side alarm");
    CHECK(o.arrow == AR_STRAIGHT, "rejected -> straight");
    CHECK(o.ego_lane == 2, "no lane change");
    it.turn_req = 0;
    o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_DRIVE, "side warn timeout -> DRIVE");
}

static void test_tl_filter()
{
    printf("== test_tl_filter (滑窗投票) ==\n");
    const float dt = 0.033f;

    // Phase1: 红绿 1:1 抖动 -> 两色窗口累计相近(无优势) -> 不确认、不停车
    {
        StateMachine sm;
        Percept p; Intent it;
        p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 60);   // 先行驶
        for (int i = 0; i < 60; i++)
        {
            p.tl_color = (i % 2 == 0) ? TL_RED : TL_GREEN;
            sm.tick(dt, p, it);
        }
        Output o = sm.tick(dt, p, it);
        CHECK(o.tl_color != TL_RED, "flickering red/green -> red NOT confirmed");
        CHECK(o.state == S_DRIVE, "flickering light must not stop car");
    }

    // Phase2: 绿灯稳定 -> 转红: 红累计>=0.4s 且占优(绿衰减)才确认
    {
        StateMachine sm;
        Percept p; Intent it;
        p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        p.tl_color = TL_GREEN;
        run(sm, p, it, dt, 90);             // 绿灯巡航(窗口填满绿)
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 10);  // 0.33s: 绿仍占优(红未达优势余量)
        CHECK(o.tl_color == TL_GREEN, "red 0.33s but green still dominates window");
        o = run(sm, p, it, dt, 30);         // 累计 1.33s: 绿衰减、红占优(灵敏档 ~0.63s 即应确认)
        CHECK(o.tl_color == TL_RED, "red accumulates & dominates -> confirmed");
        CHECK(o.state == S_DECEL || o.state == S_RED_STOP, "confirmed red -> decel");
    }
}

static void test_stop_gate()
{
    printf("== test_stop_gate ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 行人逼近 (贴近画面底部) -> 急刹 -> 停车, 行人未离开
    p.ped_H = 0.25f; p.ped_bottom = 0.90f; p.ped_dhdt = 0.2f; p.ped_strict = true;
    run(sm, p, it, dt, 100);
    Output o = sm.tick(dt, p, it);
    CHECK(o.state == S_STOP, "stopped by ped");

    // 行人还在, 按 ↑ -> 不允许起步
    it.go_cmd = true;
    o = run(sm, p, it, dt, 5);
    CHECK(o.state == S_STOP, "ped present: up key ignored");
    CHECK(o.alarm == AL_PED, "alarm stays");
    it.go_cmd = false;

    // 行人离开 (追踪丢失 -> ped_H=0): 报警灭; 持续 1s 后自动恢复 (不用按键)
    p.ped_dhdt = 0.0f; p.ped_H = 0.0f; p.ped_bottom = 0.0f; p.ped_strict = false;
    o = run(sm, p, it, dt, 8);
    CHECK(o.alarm == AL_NONE, "ped gone -> alarm off");
    CHECK(o.state == S_STOP, "briefly still stopped (1s gone-confirm)");
    o = run(sm, p, it, dt, 40);      // 满 1s
    CHECK(o.state == S_DRIVE, "ped gone 1s -> auto resume (no key)");
}

static void test_tl_hold_red()
{
    printf("== test_tl_hold_red (锁存5s+冷却恢复) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 1.0f / 30.0f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 90);   // 巡航

    // 红灯+实线 -> 减速到停
    p.tl_color = TL_RED;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
    Output o = run(sm, p, it, dt, 210);   // 7s: 确认+减速停稳
    CHECK(o.state == S_RED_STOP, "stopped at red");

    // 掉帧(UNKNOWN) 3s: 仍在锁存期 -> 保持红灯停车, 刹车灯不灭
    p.tl_color = TL_UNKNOWN;
    o = run(sm, p, it, dt, 90);   // 3s
    CHECK(o.state == S_RED_STOP, "red held through 3s unknown (latch)");
    CHECK(o.brake_light, "brake still on during latch");
    CHECK(o.alarm == AL_NONE, "no false alarm on drop");

    // 累计 5s 内仍锁存
    o = run(sm, p, it, dt, 60);   // 累计 5s
    CHECK(o.state == S_RED_STOP, "still stopped before latch timeout (5s)");

    // 超 5s -> 回未知 + 1s 冷却 -> 自动恢复行驶
    o = run(sm, p, it, dt, 60);   // 累计 7s
    CHECK(o.state == S_DRIVE, "signal lost >5s -> auto resume after cooldown");
    CHECK(!o.brake_light, "brake off after resume");
}

static void test_tl_hold_green_no_false_stop()
{
    printf("== test_tl_hold_green_no_false_stop ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 绿灯行驶中偶尔几帧识别不出 -> 不应误判成红灯停车
    for (int i = 0; i < 12; i++)
    {
        p.tl_color = (i % 4 == 0) ? TL_UNKNOWN : TL_GREEN;
        sm.tick(dt, p, it);
    }
    Output o = sm.tick(dt, p, it);
    CHECK(o.state == S_DRIVE, "green held, no false stop");
}

static void test_yellow_decel()
{
    printf("== test_yellow_decel (黄灯减速预停) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);   // 巡航

    p.tl_color = TL_YELLOW;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
    Output o = run(sm, p, it, dt, 40);   // 1.0s确认(31帧) + 数帧减速
    CHECK(o.state == S_DECEL, "yellow+solid -> DECEL");
    CHECK(o.brake_light, "yellow -> brake light on");
    CHECK(o.alarm == AL_NONE, "yellow decel no alarm");

    // 黄灯减速到停
    o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_RED_STOP, "yellow decel -> stopped");

    // 黄灯强制行驶 -> 不算闯红灯, 放行 (非报警)
    it.go_cmd = true;
    o = run(sm, p, it, dt, 5);
    CHECK(o.state == S_DRIVE, "yellow forced go -> DRIVE (not red-light run)");
    CHECK(o.alarm == AL_NONE, "no run-red alarm at yellow");
    it.go_cmd = false;
}

static void test_select_tl()
{
    printf("== test_select_tl (按车道选灯) ==\n");
    // 同排三灯: 左红 中绿 右绿 (cx, cy, state, nr, ng, ny, conf)
    std::vector<TlBox> boxes;
    boxes.push_back({ 384, 72, 1, 20, 0, 0, 0.9f });   // 左 红
    boxes.push_back({ 640, 72, 2, 0, 20, 0, 0.9f });   // 中 绿
    boxes.push_back({ 896, 72, 2, 0, 20, 0, 0.9f });   // 右 绿
    CHECK(select_tl_color(boxes, 1, -1) == TL_RED, "lane1 sees LEFTMOST lamp (red)");
    CHECK(select_tl_color(boxes, 3, -1) == TL_GREEN, "lane3 sees RIGHTMOST lamp (green)");
    // 车道2 距自车最近 (自车 x=640 -> 中灯绿)
    CHECK(select_tl_color(boxes, 2, 640) == TL_GREEN, "lane2 = MIDDLE lamp (green)");
    CHECK(select_tl_color(boxes, 2, 384) == TL_RED, "lane2 = nearest to self_cx (self left -> left red)");
    // 两灯: 车道2 回退"最近"
    std::vector<TlBox> two = { { 384, 72, 1, 20, 0, 0, 0.9f }, { 896, 72, 2, 0, 20, 0, 0.9f } };
    CHECK(select_tl_color(two, 1, -1) == TL_RED, "2 lamps: lane1 leftmost red");
    CHECK(select_tl_color(two, 2, 900) == TL_GREEN, "2 lamps: lane2 nearest fallback (right green)");
    CHECK(select_tl_color(two, 2, 350) == TL_RED, "2 lamps: lane2 nearest fallback (left red)");

    // W3 (用户定): 判不出色的灯也参与位置选灯; 该灯判不出 -> 借"隔壁相邻灯" (仅限相邻, 不跨灯)
    {
        std::vector<TlBox> mix;
        mix.push_back({ 384, 72, 1, 20, 0, 0, 0.9f });   // 左: 红(已判)
        mix.push_back({ 640, 72, 0, 0, 0, 0, 0.9f });    // 中: 判不出
        mix.push_back({ 896, 72, 2, 0, 20, 0, 0.9f });   // 右: 绿(已判)
        CHECK(select_tl_color(mix, 2, 640) == TL_RED, "W3: middle undecoded -> borrow adjacent (tie->left red)");
        CHECK(select_tl_color(mix, 1, -1) == TL_RED, "W3: lane1 leftmost red kept");
        CHECK(select_tl_color(mix, 3, -1) == TL_GREEN, "W3: lane3 rightmost green kept");
        mix[0].tl_state = 0;                              // 左也判不出 (中仍未判出)
        CHECK(select_tl_color(mix, 1, -1) == TL_UNKNOWN, "W3: leftmost undecoded + adjacent undecoded -> UNKNOWN (仅借隔壁)");
        mix[1].tl_state = 2;                              // 中: 绿
        CHECK(select_tl_color(mix, 1, -1) == TL_GREEN, "W3: leftmost undecoded -> borrow adjacent middle (green)");
    }

    // 右灯变红: 车道3 看右 -> 红
    boxes[2].tl_state = 1;
    CHECK(select_tl_color(boxes, 3, -1) == TL_RED, "lane3 sees right red after change");

    // 单个灯
    std::vector<TlBox> one = { { 640, 72, 1, 20, 0, 0, 0.9f } };
    CHECK(select_tl_color(one, 2, 640) == TL_RED, "single lamp red");

    // 无有效灯 (HSV 全未知) -> UNKNOWN
    std::vector<TlBox> und = { { 384, 72, 0, 0, 0, 0, 0.9f }, { 640, 72, 0, 0, 0, 0, 0.9f } };
    CHECK(select_tl_color(und, 1, -1) == TL_UNKNOWN, "all undecodable -> UNKNOWN");

    // 两排: 近排2灯 远排1灯 -> 取灯数多的近排 (before 规则: 灯数最多优先)
    std::vector<TlBox> twoRows;
    twoRows.push_back({ 384, 72, 1, 20, 0, 0, 0.9f });
    twoRows.push_back({ 640, 72, 2, 0, 20, 0, 0.9f });
    twoRows.push_back({ 640, 20, 2, 0, 20, 0, 0.6f });   // 远处单灯
    CHECK(select_tl_color(twoRows, 1, -1) == TL_RED, "dominant row used, lane1 leftmost red");

    // 近远两排: 远排3灯 近排2灯 -> 取灯数最多的远排 (before 规则)
    {
        std::vector<TlBox> nr2;
        nr2.push_back({ 300, 18, 1, 20, 0, 0, 0.8f });   // 远处 左 红
        nr2.push_back({ 500, 18, 2, 0, 20, 0, 0.8f });   // 远处 中 绿
        nr2.push_back({ 700, 18, 2, 0, 20, 0, 0.8f });   // 远处 右 绿
        nr2.push_back({ 420, 72, 1, 20, 0, 0, 0.9f });   // 近处 左 红
        nr2.push_back({ 820, 72, 2, 0, 20, 0, 0.9f });   // 近处 右 绿
        CHECK(select_tl_color(nr2, 1, -1) == TL_RED, "most-lamp row wins (far 3 lamps), lane1 leftmost red");
        CHECK(select_tl_color(nr2, 3, -1) == TL_GREEN, "far row: lane3 rightmost green");
    }

    // 回归: 检测顺序打乱 + 远排灯夹在近排两灯之间
    //   (不按 cy 排序时近排会被拆成单灯, 并列时选到"更靠上"的远排 -> 选错灯)
    std::vector<TlBox> scrambled;
    scrambled.push_back({ 384, 72, 1, 20, 0, 0, 0.9f });   // 近排 左: 红
    scrambled.push_back({ 640, 20, 1, 20, 0, 0, 0.6f });   // 远排 单灯: 红
    scrambled.push_back({ 896, 72, 2, 0, 20, 0, 0.9f });   // 近排 右: 绿
    CHECK(select_tl_color(scrambled, 1, -1) == TL_RED, "scrambled order: lane1 near-left red");
    CHECK(select_tl_color(scrambled, 3, -1) == TL_GREEN,
          "scrambled order: lane3 must see NEAR-right green (not far red)");
}

static void test_red_creep()
{
    printf("== test_red_creep (红灯刹停规则: 实线立即停 / 无实线确认满15帧停) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // ① 红灯 + 虚线(无实线): 滑窗确认(累计0.4s且占优)后先缓行, 再满 stop_confirm(15帧) -> 刹停
    p.tl_color = TL_RED;
    Output o = run(sm, p, it, dt, 45);
    CHECK(o.state == S_DECEL, "red+dashed -> DECEL");
    CHECK(o.brake_light, "brake on");
    CHECK(o.speed > 8.0f, "confirm phase: creeping (no instant stop)");
    o = run(sm, p, it, dt, 200);
    CHECK(o.state == S_RED_STOP, "dashed: stops after stop-confirm gate (no more stuck creeping)");
    CHECK(o.speed <= 0.01f, "stopped");

    // ② 变绿恢复 -> 红灯 + 实线: 确认后立即刹停
    p.tl_color = TL_GREEN;
    o = run(sm, p, it, dt, 60);
    CHECK(o.state == S_DRIVE, "green -> resume");
    p.lane_type[0] = LT_SOLID;
    p.tl_color = TL_RED;
    o = run(sm, p, it, dt, 150);
    CHECK(o.state == S_RED_STOP, "solid: stops");
    CHECK(o.speed <= 0.01f, "stopped (solid)");
}

static void test_reset_key()
{
    printf("== test_reset_key (R 归正常) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 30);

    it.turn_req = 1;
    Output o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_BLOCKED, "blocked first");
    CHECK(o.alarm == AL_SOLID_LINE, "alarm on");
    it.turn_req = 0;

    it.reset_cmd = true;
    o = sm.tick(dt, p, it);
    CHECK(o.state == S_DRIVE, "R -> back to DRIVE");
    CHECK(o.alarm == AL_NONE, "alarm cleared");
    CHECK(o.ego_lane == 2, "lane reset to 2");
    CHECK(!o.brake_light, "brake off");
    it.reset_cmd = false;
    o = sm.tick(dt, p, it);
    CHECK(o.state == S_DRIVE, "stays drive after reset");
}

static void test_danger_near_gate()
{
    printf("== test_danger_near_gate (远车不刹, 近车急刹) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 前车但无碰撞特征 (框高不足) -> 不刹 (只做碰撞预警)
    p.front_H = 0.10f;
    p.front_dhdt = 1.0f;
    p.front_bottom = 0.20f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "no collision feature -> no brake");

    // 拉近 (框底 0.7, 框高>0.18 + 变率>0.8) -> 碰撞持续确认后报警急刹
    p.front_H = 0.25f;
    p.front_bottom = 0.70f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_FCW_BRAKE, "collision -> FCW_BRAKE");
    CHECK(o.alarm == AL_FCW, "fcw alarm");
}

static void test_danger_hold_dropout()
{
    printf("== test_danger_hold_dropout (断续识别仍触发) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 危险目标断断续续出现 (每 3 帧丢 1 帧) -> 仍应触发并保持
    p.ped_H = 0.25f;
    p.ped_bottom = 0.90f;
    p.ped_strict = true;
    for (int i = 0; i < 40; i++)
    {
        p.ped_dhdt = (i % 3 == 2) ? 0.0f : 0.20f;   // 1/3 帧丢失
        sm.tick(dt, p, it);
    }
    Output o = sm.tick(dt, p, it);
    CHECK((o.state == S_PED_BRAKE || o.state == S_STOP) && o.alarm == AL_PED,
          "intermittent detection still brakes and holds alarm");
    CHECK(o.speed <= 0.01f, "car stopped");
}

static void test_close_hard_and_stop_silence()
{
    printf("== test_close_hard (看不到框底 -> 也刹停 / 不报警) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 前车过近: 框底>=0.95(贴脸) + 框高>0.20 + 不在远离 + 与决策带重叠>=6% -> 刹停(不报警)
    p.front_H = 0.30f;
    p.front_bottom = 0.98f;
    p.front_dhdt = 0.001f;
    p.front_inlane = true;
    p.front_band_ov = 0.5f;
    Output o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_FCW_BRAKE && o.brake_light, "bottom-clipped -> brake");
    CHECK(o.alarm == AL_NONE, "no alarm (点刹级不报警)");
    o = run(sm, p, it, dt, 200);
    CHECK(o.state == S_STOP, "bottom-clipped close car -> full stop");

    // 框底不再贴画面底 -> 自动恢复
    p.front_bottom = 0.85f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "bottom no longer clipped -> auto resume");
}

static void test_tracker_gap_dropout()
{
    printf("== test_tracker_gap_dropout (断帧重见按真实间隔) ==\n");
    TargetTracker t;
    std::vector<float> r = { 0.4f, 0.30f, 0.10f, 0.10f };
    t.update(r, 0.033f);              // 建立轨迹
    r[3] = 0.105f;
    t.update(r, 0.033f);
    for (int i = 0; i < 8; i++) t.update({}, 0.033f);   // 掉 8 帧 (miss<15, 轨迹保留)
    float h2 = 0.145f;                // 重见: 已长大 (模拟持续逼近)
    r[3] = h2;
    float dt_gap = 9.0f * 0.033f;
    t.update(r, dt_gap);
    CHECK(t.hasTarget(), "target reappears");
    // dHdt 按真实间隔算, 应 > 0.02 (逼近) 而非被断帧归零
    CHECK(t.dHdt() > 0.02f, "gap-aware dHdt positive after dropout");
}

static void test_danger_stale_frame()
{
    printf("== test_danger_stale_frame (YOLO慢: 旧帧夹在危险帧之间仍触发) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 追踪器在旧帧期间保留变率 -> ped_dhdt 保持 -> 持续确认后触发
    p.ped_H = 0.25f;
    p.ped_bottom = 0.90f;
    p.ped_strict = true;
    for (int i = 0; i < 20; i++)
    {
        p.ped_dhdt = 0.20f;   // 追踪器旧帧保留 rate, 不再清零
        sm.tick(dt, p, it);
    }
    Output o = sm.tick(dt, p, it);
    CHECK((o.state == S_PED_BRAKE || o.state == S_STOP) && o.alarm == AL_PED,
          "sustained ped detection triggers");
}

static void test_tl_misdetect_not_stop()
{
    printf("== test_tl_misdetect_not_stop (瞬时误识别不停死) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;   // 有实线
    run(sm, p, it, dt, 60);

    // 误识别: 红 40 帧 (>= 1.0s 确认) -> 减速但未停死 (停稳门 15 帧未满)
    p.tl_color = TL_RED;
    Output o = run(sm, p, it, dt, 40);
    CHECK(o.state == S_DECEL, "misdetect -> decel but not stopped");
    CHECK(o.speed > 5.0f, "not stopped yet (stop-confirm gate)");

    p.tl_color = TL_GREEN;
    o = run(sm, p, it, dt, 60);   // 绿确认(1.0s) + 加速恢复
    CHECK(o.state == S_DRIVE, "back to green -> drive");
    CHECK(o.speed > 20.0f, "resumed driving");
}

static void test_tl_real_red_stops()
{
    printf("== test_tl_real_red_stops (真实红灯持续后停死) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
    run(sm, p, it, dt, 60);

    p.tl_color = TL_RED;
    Output o = run(sm, p, it, dt, 100);
    CHECK(o.state == S_RED_STOP, "sustained red -> full stop");
    CHECK(o.speed <= 0.01f, "stopped");
    CHECK(o.brake_light, "brake on");
}

static void test_tl_misdetect_resume()
{
    printf("== test_tl_misdetect_resume (误识别消失 -> 恢复行驶) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
    run(sm, p, it, dt, 60);

    p.tl_color = TL_RED;
    Output o = run(sm, p, it, dt, 45);   // 1.5s: 红累计 0.4s 且占优 -> DECEL
    CHECK(o.state == S_DECEL, "decel on misdetect");

    p.tl_color = TL_UNKNOWN;   // 误识别消失
    o = run(sm, p, it, dt, 90);          // 3s: 锁存期内保持(不立刻恢复)
    CHECK(o.state != S_DRIVE, "held during latch (<5s)");
    o = run(sm, p, it, dt, 150);         // 累计 8s: 锁存超时 + 冷却 -> 恢复行驶
    CHECK(o.state == S_DRIVE, "signal lost -> resume drive");
}

static void test_tracker_stale_keep_rate()
{
    printf("== test_tracker_stale_keep_rate (陈旧帧保留 rate) ==\n");
    TargetTracker t;
    std::vector<float> r = { 0.4f, 0.30f, 0.10f, 0.10f };
    t.update(r, 0.033f);              // 建立轨迹
    r[3] = 0.12f;
    t.update(r, 0.033f);              // 框变大 -> rate>0
    CHECK(t.dHdt() > 0.05f, "growth gives positive rate");
    t.update(r, 0.033f);              // 陈旧帧(同框) -> rate 保留不清零
    t.update(r, 0.033f);
    t.update(r, 0.033f);
    CHECK(t.dHdt() > 0.05f, "stale frames keep last rate");
    r[3] = 0.14f;                     // 继续变大
    t.update(r, 0.033f);
    CHECK(t.dHdt() > 0.02f, "rate continues after stale gap");
}

//------------------------------------------------------------------------------
// 前车危险刹停后的恢复: 前车"在远离"(dhdt<-0.02) 即使还在画面里也自动恢复; 静止不走则不恢复
//------------------------------------------------------------------------------
static void test_fcw_stop_resume()
{
    printf("== test_fcw_stop_resume (前车刹停恢复: 远离即走) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 前车碰撞 -> 报警 + 刹停
    p.front_H = 0.25f; p.front_bottom = 0.60f; p.front_dhdt = 0.3f; p.front_inlane = true;
    Output o = run(sm, p, it, dt, 60);
    CHECK(o.state == S_STOP, "fcw collision -> stopped");

    // 前车静止(仍近) -> 不恢复 (排队场景)
    p.front_H = 0.25f; p.front_dhdt = 0.0f;
    o = run(sm, p, it, dt, 40);
    CHECK(o.state == S_STOP, "front car still there -> keep stopped");

    // 前车在远离 (框在缩小, 仍在画面里 H=0.10) -> 自动恢复
    p.front_H = 0.10f; p.front_dhdt = -0.05f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "front car receding -> auto resume");
}

static void test_ttc_tier()
{
    printf("== test_ttc_tier (TTC 代理分级: 远猛/近缓均判) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 碰撞特征: 框高大 + 变率大, 中心在自车道带内 -> 持续确认后报警
    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_FCW_BRAKE, "collision signature triggers");
    CHECK(o.alarm == AL_FCW, "fcw alarm");

    // 阈值边界 (coll_rate=0.2): 变率 0.3 -> 报警; 变率 0.1 -> 不报警
    {
        StateMachine sm2; Percept p2; Intent it2;
        p2.tl_color = TL_GREEN; p2.has_lanes = true;
        p2.lane_type[0] = LT_DASHED; p2.lane_type[1] = LT_DASHED;
        run(sm2, p2, it2, dt, 60);
        p2.front_inlane = true; p2.front_H = 0.25f; p2.front_bottom = 0.60f;
        p2.front_dhdt = 0.3f;
        Output o2 = run(sm2, p2, it2, dt, 12);
        CHECK(o2.alarm == AL_FCW, "rate 0.3 > 0.2 -> alarm (new threshold)");
    }
    {
        StateMachine sm3; Percept p3; Intent it3;
        p3.tl_color = TL_GREEN; p3.has_lanes = true;
        p3.lane_type[0] = LT_DASHED; p3.lane_type[1] = LT_DASHED;
        run(sm3, p3, it3, dt, 60);
        p3.front_inlane = true; p3.front_H = 0.25f; p3.front_bottom = 0.60f;
        p3.front_dhdt = 0.1f;
        Output o3 = run(sm3, p3, it3, dt, 12);
        CHECK(o3.alarm == AL_NONE, "rate 0.1 < 0.2 -> no alarm");
    }
}

static void test_intrusion_gate()
{
    printf("== test_intrusion_gate (侵占才触发, 未侵占不触发) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 中心不在自车道带内缩 0.1 内 (邻道/对向车) -> 不触发
    p.front_H = 0.25f;
    p.front_bottom = 0.62f;
    p.front_dhdt = 1.0f;
    p.front_inlane = false;
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "out-of-lane car -> no brake");

    // 中心在带内 + 碰撞特征 -> 持续确认后报警
    p.front_inlane = true;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_FCW_BRAKE, "in-lane collision -> brake");
    CHECK(o.alarm == AL_FCW, "fcw alarm");
    CHECK(o.alarm == AL_FCW, "fcw alarm");
}

static void test_momentary_growth_hold()
{
    printf("== test_momentary_growth_hold (一瞬间变大 -> 刹车持续短暂时间) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 6);     // 持续 6 帧确认碰撞
    CHECK(o.state == S_FCW_BRAKE, "sustained collision -> brake");

    p.front_dhdt = 0.0f;                  // 不再变大 (但也没远离)
    o = run(sm, p, it, dt, 15);           // 持有期内继续刹 (防闪烁)
    CHECK(o.state == S_FCW_BRAKE, "brake held short time");

    o = run(sm, p, it, dt, 40);           // 持有结束 -> 恢复正常
    CHECK(o.state == S_DRIVE, "hold expired -> resume");
}

static void test_retreat_cancels_early()
{
    printf("== test_retreat_cancels_early (目标远离立即取消) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 6);
    CHECK(o.state == S_FCW_BRAKE, "triggered");

    p.front_dhdt = -0.03f;                // 目标远离
    o = run(sm, p, it, dt, 6);
    CHECK(o.state == S_DRIVE, "retreating target -> cancel immediately");
}

static void test_near_brake_no_alarm()
{
    printf("== test_near_brake_no_alarm (拥堵/前车过近: 只刹不报警) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 前车过近但无碰撞特征 -> 不再点刹 (只做碰撞预警)
    p.front_H = 0.15f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 0.04f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 200);
    CHECK(o.state == S_DRIVE, "near car without collision -> no brake");
}

static void test_side_shallow_no_trigger()
{
    printf("== test_side_shallow_no_trigger (中心在自车道带外 -> 不触发) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 对向/邻道车: 中心在带外 (即使碰撞特征全满足) -> 不触发
    p.front_H = 0.25f;
    p.front_bottom = 0.62f;
    p.front_dhdt = 1.0f;
    p.front_inlane = false;
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "out-of-lane car -> no brake");
}

static void test_side_deep_out_lane_no_trigger()
{
    printf("== test_side_deep_out_lane (深侵占但中心在带外 -> 不触发) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = false;               // 中心在带外
    p.front_deep = 0.5f;                  // 即使 1/3 深侵占
    Output o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "deep but out-of-lane -> no trigger");
}

static void test_confirm_dropout_tolerant()
{
    printf("== test_confirm_dropout_tolerant (持续确认中短暂丢帧不清零) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = true;
    run(sm, p, it, dt, 10);               // 确认碰撞 (碰撞确认 8 帧 [6->8])
    Output o = sm.tick(dt, p, it);
    CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_FCW, "confirmed");

    // 短暂丢 2 帧 (目标消失) -> 计数衰减不清零, 报警保持
    Percept p0 = p;
    p0.front_H = 0.0f; p0.front_dhdt = 0.0f;
    for (int i = 0; i < 2; i++) { o = sm.tick(dt, p0, it); }
    CHECK(o.alarm == AL_FCW, "alarm held through brief dropout");

    // 恢复危险 -> 报警继续
    o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_FCW, "resumes confirmed");
}

static void test_parked_beside_no_hard()
{
    printf("== test_parked_beside_no_hard (路边大车侵占但静止 -> 不误急刹) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 大框 + 看不到框底, 但与决策带重叠不足 (路边车) -> 不误刹
    p.front_H = 0.30f;
    p.front_bottom = 0.98f;
    p.front_dhdt = 0.0f;
    p.front_inlane = false;
    p.front_band_ov = 0.02f;              // 2% < 6% -> 不算占带
    Output o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_DRIVE, "parked beside-lane car -> no brake");

    // 侵占带 10% 但中心仍在车道外 (隔壁车道/路边) -> 新规: 不算前车过近 (防隔壁车道误停/误播报)
    p.front_band_ov = 0.10f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "out-of-lane invader (center outside) -> no stop");

    // 自车道内近车 (中心在带内) -> 前车过近依旧生效: 刹停, 无报警
    p.front_inlane = true;
    o = run(sm, p, it, dt, 200);
    CHECK(o.state == S_STOP, "in-lane close car -> stop (no alarm)");
    CHECK(o.alarm == AL_NONE, "no alarm for level-1 close");
}

static void test_lane_band_resolve()
{
    printf("== test_lane_band_resolve (车道带解析: 坏拟合回退中央) ==\n");
    float xl, xr; bool lb;
    // 正常车道: 500..780 (1280 宽) -> 用车道带
    resolve_lane_band(500, 780, 1280, xl, xr, lb);
    CHECK(lb && xl == 500 && xr == 780, "valid lane fit -> lane band");
    // 过窄 (20px) -> 回退中央 1/3
    resolve_lane_band(700, 720, 1280, xl, xr, lb);
    CHECK(!lb && xl == 1280.0f / 3.0f && xr == 1280.0f * 2.0f / 3.0f, "too narrow -> center fallback");
    // 左线在 0.1W 外 -> 回退
    resolve_lane_band(50, 780, 1280, xl, xr, lb);
    CHECK(!lb, "left line outside 0.1W -> center fallback");
    // 重叠 -> 回退
    resolve_lane_band(600, 600, 1280, xl, xr, lb);
    CHECK(!lb, "overlapping lines -> center fallback");
    // 无车道线 (0,0) -> 回退
    resolve_lane_band(0, 0, 1280, xl, xr, lb);
    CHECK(!lb, "no lanes -> center fallback");
}

static void test_classify_band()
{
    printf("== test_classify_band (侵占: 骑跨穿入>=20%%框宽 / 中心在带内) ==\n");
    bool intrude, strict;
    float nl = 500.0f / 1280.0f, nr = 780.0f / 1280.0f, nlw = 280.0f / 1280.0f;
    // 正前方整框在带内 -> 严格+侵占
    classify_band(0.42f, 0.58f, 0.16f, nl, nr, nlw, intrude, strict);
    CHECK(strict && intrude, "centered box -> strict + intrude");
    // 右侧骑跨 20% 框宽 -> 侵占但非严格
    classify_band(0.55f, 0.75f, 0.20f, nl, nr, nlw, intrude, strict);
    CHECK(!strict && intrude, "straddle right >=20% -> intrude");
    // 完全在邻道 (未骑跨) -> 不侵占
    classify_band(0.68f, 0.76f, 0.08f, nl, nr, nlw, intrude, strict);
    CHECK(!intrude, "fully adjacent -> no intrude");
    // 左侧骑跨 >=20% -> 侵占
    classify_band(0.30f, 0.42f, 0.12f, nl, nr, nlw, intrude, strict);
    CHECK(intrude, "straddle left >=20% -> intrude");
    // 碰线但不深 (<20% 框宽) -> 不侵占 (防贴线驶过误判)
    classify_band(0.63f, 0.67f, 0.04f, nl, nr, nlw, intrude, strict);
    CHECK(!intrude, "touch line shallow -> no intrude");
}

static void test_collision_window()
{
    printf("== test_collision_window (框高与变率不同帧, 窗口内先后命中) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 第1帧: 框高大(0.25) 但变率低; 之后: 变率大(1.0) 框高小 -> 窗口内先后命中
    p.front_inlane = true;
    p.front_bottom = 0.60f;
    p.front_H = 0.25f;
    p.front_dhdt = 0.10f;
    sm.tick(dt, p, it);
    p.front_H = 0.10f;
    p.front_dhdt = 1.0f;
    Output o = run(sm, p, it, dt, 8);
    CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_FCW,
          "H and rate in different frames within window -> collision");
}

static void test_lane_zone()
{
    printf("== test_lane_zone (俯视图车道模型: 4线插值 -> zone) ==\n");
    float vx[4] = { 360, 500, 780, 920 };   // 左外/左内/右内/右外 (sim 底端)
    CHECK(lane_zone_of(vx, 640, 1280) == 2, "ego lane -> zone 2");
    CHECK(lane_zone_of(vx, 450, 1280) == 1, "left lane -> zone 1");
    CHECK(lane_zone_of(vx, 300, 1280) == 0, "beyond left -> zone 0");
    CHECK(lane_zone_of(vx, 850, 1280) == 3, "right lane -> zone 3");
    CHECK(lane_zone_of(vx, 1000, 1280) == 4, "beyond right -> zone 4");
    // 缺外线: 仍能判自车道/邻道
    float vx2[4] = { -1, 500, 780, -1 };
    CHECK(lane_zone_of(vx2, 640, 1280) == 2, "no outer, center -> zone 2");
    CHECK(lane_zone_of(vx2, 450, 1280) == 1, "no outer, left -> zone 1");
    // 无线: 三等分
    float vx3[4] = { -1, -1, -1, -1 };
    CHECK(lane_zone_of(vx3, 300, 1280) == 1, "no lanes, left third -> zone 1");
    CHECK(lane_zone_of(vx3, 640, 1280) == 2, "no lanes, center -> zone 2");
    CHECK(lane_zone_of(vx3, 1000, 1280) == 3, "no lanes, right -> zone 3");
}

static void test_collision_alarm_downgrade()
{
    printf("== test_collision_alarm_downgrade (碰撞报警保持后降级点刹) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 碰撞确认 -> 报警
    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 8);
    CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_FCW, "collision confirmed -> alarm");

    // 特征消失, 变成贴脸静止 -> 报警保持(45帧≈1.5s): 期间急刹继续, 报警一直为 4
    p.front_dhdt = 0.0f;
    p.front_bottom = 0.85f;
    o = run(sm, p, it, dt, 25);
    CHECK(o.alarm == AL_FCW, "alarm held during hold window (>=1.5s)");
    o = run(sm, p, it, dt, 90);      // 保持期满 (含刹停后特征收尾)
    CHECK(o.alarm == AL_NONE, "alarm downgraded after hold");
}

static void test_no_residual_alarm()
{
    printf("== test_no_residual_alarm (碰撞解除后无余电误报) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 碰撞确认 -> 报警
    p.front_H = 0.25f;
    p.front_bottom = 0.60f;
    p.front_dhdt = 1.0f;
    p.front_inlane = true;
    Output o = run(sm, p, it, dt, 8);
    CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_FCW, "collision -> alarm");

    // 目标消失 -> 危险退出; 报警按保持时间(45帧≈1.5s)收尾 (不再一瞬间清零)
    p.front_H = 0.0f; p.front_dhdt = 0.0f; p.front_bottom = 0.0f;
    o = run(sm, p, it, dt, 10);
    CHECK(sm.state() == S_DRIVE, "target gone -> drive");
    CHECK(o.alarm == AL_FCW, "alarm persists (>=1.5s display)");

    // 保持期满 -> 报警清除 (最终无余电)
    o = run(sm, p, it, dt, 50);
    CHECK(o.alarm == AL_NONE, "hold expired -> alarm cleared (no residual)");

    // 之后仅"框底可见"(未到画面底) -> 不触发, 报警保持 0 (无余电)
    p.front_H = 0.25f;
    p.front_bottom = 0.85f;
    p.front_dhdt = 0.0f;
    p.front_band_ov = 0.5f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "bottom visible -> no action");
    CHECK(o.alarm == AL_NONE, "no residual alarm");
}

//------------------------------------------------------------------------------
// 前车危险报警保持: 二级触发后切"贴脸" -> 报警保持 ≥1.5s (串口持续 4);
//   只出现贴脸、从未触发二级 -> 报警始终 0 (一级不报警)
//------------------------------------------------------------------------------
static void test_fcw_alarm_hold()
{
    printf("== test_fcw_alarm_hold (前车危险保持/一级不报警) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // A) 只出现"看不到框底"(从未触发二级) -> 刹停但报警始终 0 (串口 byte8=0)
    p.front_H = 0.30f; p.front_bottom = 0.98f; p.front_dhdt = 0.0f; p.front_inlane = true;
    p.front_band_ov = 0.5f;
    Output o = run(sm, p, it, dt, 80);
    CHECK(o.state == S_STOP, "level-1 only -> stops (no alarm)");
    CHECK(o.alarm == AL_NONE, "level-1 only -> alarm stays 0 (serial 0)");

    // B) 触发二级 -> 报警 4 (停车等待中也会置位)
    p.front_H = 0.25f; p.front_bottom = 0.60f; p.front_dhdt = 0.3f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.alarm == AL_FCW, "level-2 -> alarm 4 (serial 4)");

    // C) 切回"框底可见" -> 报警保持 (≥1.5s 内仍为 4, 串口持续发 4)
    p.front_H = 0.26f; p.front_bottom = 0.85f; p.front_dhdt = 0.0f;
    o = run(sm, p, it, dt, 40);      // 40 帧 ≈ 1.33s < 45 帧保持
    CHECK(o.alarm == AL_FCW, "switch to level-1: alarm held (>=1.33s)");
    o = run(sm, p, it, dt, 90);      // 保持期满 (含刹停后特征收尾)
    CHECK(o.alarm == AL_NONE, "hold expired -> alarm off (level-1 silent)");
}

//------------------------------------------------------------------------------
// 限速牌锁存: 连续同值确认 / 不同值不跳 / 断检出重新计数 / TTL 过期 / 刷新 / reset
//------------------------------------------------------------------------------
static void test_speed_latch()
{
    printf("== test_speed_latch ==\n");
    SpeedLatch L;
    CHECK(L.value == 0, "init: no limit");
    CHECK(!L.feed(60), "1st hit -> no change");
    CHECK(L.value == 0, "1st hit -> still no limit");
    CHECK(L.feed(60), "2nd same hit -> latch");
    CHECK(L.value == 60, "latched 60");
    CHECK(!L.feed(60), "same value again -> no change flag");
    CHECK(L.value == 60, "still 60");

    L.feed(50);                        // 不同值 -> 只换候选, 不切锁存 (防 pl60/pl50 误检跳动)
    CHECK(L.value == 60, "different value alone does not switch");
    L.feed(50);                        // 连续第 2 次才切换
    CHECK(L.value == 50, "2nd same new value switches");

    L.feed(80);
    L.feed(0);                         // 丢帧: 不计数也不清零
    CHECK(L.value == 50, "gap does not reset streak");
    L.feed(80);                        // 同值第 2 次命中 -> 跨丢帧确认
    CHECK(L.value == 80, "confirmed across a gap");

    L.feed(60);                        // 不同值 -> 80 计数清零
    L.feed(0);
    CHECK(L.value == 80, "different value + gap -> not confirmed");
    L.feed(60);
    CHECK(L.value == 60, "2 same hits after value change -> switch");

    for (int i = 0; i < 610; i++) L.tick(0.1f);      // 61s 无刷新
    CHECK(L.value == 0, "TTL expiry clears limit");

    L.feed(40); L.feed(40);
    CHECK(L.value == 40, "re-latch after expiry");

    for (int i = 0; i < 300; i++) L.tick(0.1f);      // 30s
    CHECK(L.value == 40, "still alive at 30s");
    L.feed(40);                                       // 同值重复确认 -> 刷新 TTL
    for (int i = 0; i < 400; i++) L.tick(0.1f);      // 再 40s (不刷新则应 70s 过期)
    CHECK(L.value == 40, "refresh extends TTL");

    L.reset();
    CHECK(L.value == 0, "reset clears");
    CHECK(L.feed(0) == false && L.value == 0, "feed 0 stays empty");
}

//------------------------------------------------------------------------------
// 超速: 限速自适应巡航 / Shift 模拟油门 / 报警优先级 / 慢回落解除 / R 归正
//------------------------------------------------------------------------------
static void test_overspeed()
{
    printf("== test_overspeed ==\n");
    StateMachine sm;
    Percept p;
    Intent it;
    const float dt = 0.033f;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED;
    p.lane_type[1] = LT_DASHED;
    p.tl_color = TL_GREEN;

    // 无牌: 巡航 40 不变, 无报警
    Output o = run(sm, p, it, dt, 120);
    CHECK(o.speed_limit == 0, "no sign -> limit 0");
    CHECK(o.alarm == AL_NONE, "no sign -> no overspeed");
    CHECK(o.speed > 39.0f && o.speed < 41.0f, "cruise 40 unchanged");

    // 识别到限速 60: 目标 = 60-3 = 57, 从巡航 40 缓慢提升 (少提升 ~8km/h/s)
    p.speed_limit = 60;
    o = run(sm, p, it, dt, 30);              // 1s
    CHECK(o.speed > 44.0f && o.speed < 51.0f, "rise gently (少提升 ~8km/h/s)");
    o = run(sm, p, it, dt, 120);             // 再 3s -> 到 57
    CHECK(o.speed > 56.0f && o.speed < 58.5f, "settle at limit-3 (57)");
    CHECK(o.speed_limit == 60, "limit passthrough to output");
    CHECK(o.alarm == AL_NONE, "limit 60 -> no alarm");

    // Shift 模拟油门 -> 超过 62 -> 超速报警
    it.accel_cmd = true;
    o = run(sm, p, it, dt, 90);
    CHECK(o.speed > 70.0f, "throttle accelerates");
    CHECK(o.alarm == AL_OVERTAKE, "overspeed alarm");

    // 松开 Shift: 回落(多减低 ~20km/h/s) -> 目标 = 限速-3 = 57
    it.accel_cmd = false;
    o = run(sm, p, it, dt, 300);
    CHECK(o.speed > 56.0f && o.speed < 58.5f, "fallback target = limit-3 (57)");
    CHECK(o.alarm == AL_NONE, "alarm cleared after fallback");

    // 其它报警优先: 再超速 + 行人危险 -> AL_PED
    it.accel_cmd = true;
    o = run(sm, p, it, dt, 60);
    CHECK(o.alarm == AL_OVERTAKE, "overspeed again");
    p.ped_strict = true;
    p.ped_H = 0.30f;
    p.ped_dhdt = 0.10f;
    p.ped_bottom = 0.90f;
    o = run(sm, p, it, dt, 20);
    CHECK(o.alarm == AL_PED, "ped alarm has priority over overspeed");
    p.ped_strict = false; p.ped_H = 0; p.ped_dhdt = 0; p.ped_bottom = 0;
    it.accel_cmd = false;
    o = run(sm, p, it, dt, 250);
    CHECK(o.alarm == AL_NONE, "no alarm after ped leaves");

    // 低限速: 超过了就回落到 限速-3 = 27
    p.speed_limit = 30;
    o = run(sm, p, it, dt, 300);
    CHECK(o.speed <= 27.5f, "fallback to 30-3 = 27");
    CHECK(o.alarm == AL_NONE, "no overspeed after fallback");

    // 低限速下 Shift 也能演示超速
    it.accel_cmd = true;
    o = run(sm, p, it, dt, 60);
    CHECK(o.speed > 32.0f, "throttle over low limit");
    CHECK(o.alarm == AL_OVERTAKE, "overspeed on low limit");
    it.accel_cmd = false;

    // R 归正: 清超速报警
    it.reset_cmd = true;
    o = run(sm, p, it, dt, 2);
    CHECK(o.alarm == AL_NONE, "reset clears overspeed alarm");
}

static void test_overspeed_over_fcw()
{
    printf("== test_overspeed_over_fcw (限速牌播报优先于前车) ==\n");
    StateMachine sm; Percept p; Intent it;
    const float dt = 0.033f;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    p.tl_color = TL_GREEN;
    p.speed_limit = 30;
    run(sm, p, it, dt, 90);           // 巡航 (限速30 -> 27)
    it.accel_cmd = true;              // 油门 -> 超速
    Output o = run(sm, p, it, dt, 60);
    CHECK(o.alarm == AL_OVERTAKE, "overspeed active");

    // 前车危险同时发生 -> 播报仍应为超速 (限速牌 > 前车)
    p.front_H = 0.25f; p.front_bottom = 0.68f; p.front_dhdt = 1.0f; p.front_inlane = true;
    o = run(sm, p, it, dt, 10);       // 危险确认, 车速仍超限
    CHECK(o.state == S_FCW_BRAKE, "fcw brake triggered");
    CHECK(o.alarm == AL_OVERTAKE, "overspeed keeps priority over FCW");

    // 速度回落 <= 限速 -> 超速解除 -> 播报恢复到前车危险
    it.accel_cmd = false;
    p.front_dhdt = 0.5f; p.front_H = 0.22f; p.front_bottom = 0.66f;
    o = run(sm, p, it, dt, 120);
    CHECK(o.alarm == AL_FCW, "FCW broadcast resumes after overspeed cleared");
}

//------------------------------------------------------------------------------
// 3D 形体映射: COCO/cat -> kind (摩托/自行车/公交/轿车/行人...)
//------------------------------------------------------------------------------
static void test_sprite_kind()
{
    printf("== test_sprite_kind (COCO/cat -> 3D 形体) ==\n");
    CHECK(sprite_kind_of(3, 0, 400.0f, 640.0f) == 5, "motorbike -> motorcycle(5)");
    CHECK(sprite_kind_of(3, 0, 30.0f, 640.0f) == 5, "small motorbike still motorcycle");
    CHECK(sprite_kind_of(1, 1, 100.0f, 640.0f) == 2, "bicycle -> bicycle(2)");
    CHECK(sprite_kind_of(5, 0, 50.0f, 640.0f) == 1, "bus -> bus(1) regardless of size");
    CHECK(sprite_kind_of(7, 0, 50.0f, 640.0f) == 1, "truck -> bus/truck(1)");
    CHECK(sprite_kind_of(2, 0, 400.0f, 640.0f) == 0, "car -> car(0), NOT upgraded to bus");
    CHECK(sprite_kind_of(0, 2, 60.0f, 640.0f) == 3, "person -> pedestrian(3)");
    CHECK(sprite_kind_of(-1, 6, 60.0f, 640.0f) == 4, "obstacle -> sign/pole(4)");
    CHECK(sprite_kind_of(11, 6, 60.0f, 640.0f) == 6, "cone(coco11) -> cone sprite(6)");
    CHECK(sprite_kind_of(12, 6, 60.0f, 640.0f) == 7, "water(coco12) -> water barrier sprite(7)");
    CHECK(sprite_kind_of(11, 5, 60.0f, 640.0f) == -1, "stop sign: no 3D scene sprite");
    CHECK(sprite_kind_of(9, 4, 60.0f, 640.0f) == -1, "traffic light: top lamps, not sprite");
    CHECK(sprite_kind_of(-1, 0, 400.0f, 640.0f) == 1, "sim data: big motor -> bus fallback");
    CHECK(sprite_kind_of(-1, 0, 100.0f, 640.0f) == 0, "sim data: motor -> car fallback");
    CHECK(sprite_kind_of(-1, 1, 100.0f, 640.0f) == 2, "sim data: non-motor -> bicycle");
}

//------------------------------------------------------------------------------
// 停车牌: 上升沿触发短暂减速(不停车) -> 自动恢复; 徽标生命周期; 危险优先
//------------------------------------------------------------------------------
static void test_stop_sign_slow()
{
    printf("== test_stop_sign_slow (STOP牌短暂减速) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    Output o = run(sm, p, it, dt, 120);
    CHECK(o.state == S_DRIVE, "cruising before stop sign");
    CHECK(!o.stop_ui, "no badge before sign");

    // 检出停车牌 -> 减速 + 徽标 + 刹车灯, 车道箭头保持
    p.stop_sign = true;
    o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_STOP_SIGN, "stop sign -> S_STOP_SIGN");
    CHECK(o.stop_ui, "badge appears on detection");
    CHECK(o.brake_light, "brake light on");
    CHECK(o.arrow == AR_STRAIGHT, "lane arrow kept while slowing");

    // 全程不低于下限 (不停车)
    float vmin = 999.0f;
    for (int i = 0; i < 60; i++)
    {
        o = sm.tick(dt, p, it);
        if (o.speed < vmin) vmin = o.speed;
    }
    CHECK(vmin >= 14.0f, "never stops (speed stays >= floor)");

    // 减速结束 + 牌子离开 -> 自动恢复正常行驶, 徽标消失
    p.stop_sign = false;
    o = run(sm, p, it, dt, 90);
    CHECK(o.state == S_DRIVE, "auto resume normal driving");
    CHECK(!o.brake_light, "brake released");
    CHECK(o.alarm == AL_NONE, "no alarm for stop sign");
    CHECK(!o.stop_ui, "badge gone after resume");
    CHECK(o.speed > 20.0f, "speed recovered");

    // 第二个牌子 (冷却期后) 能再次触发
    p.stop_sign = true;
    o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_STOP_SIGN, "second sign triggers again");
    p.stop_sign = false;
    o = run(sm, p, it, dt, 150);

    // 减速中行人危险 -> 行人优先
    p.stop_sign = true;
    o = run(sm, p, it, dt, 2);
    CHECK(o.state == S_STOP_SIGN, "third trigger for priority test");
    p.ped_strict = true;
    p.ped_H = 0.30f;
    p.ped_dhdt = 0.15f;
    p.ped_bottom = 0.90f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_PED_BRAKE, "ped danger overrides stop-sign slow-down");
    p.ped_strict = false; p.ped_H = 0; p.ped_dhdt = 0; p.ped_bottom = 0;
    p.stop_sign = false;
}

//------------------------------------------------------------------------------
// 危险高亮判定 (四处视图共用): 报警闪红 / 点刹常亮(自车道) / 侧方常亮 / 后方闪红
//------------------------------------------------------------------------------
static void test_danger_mark()
{
    printf("== test_danger_mark (危险标红判定) ==\n");
    DangerMark m = danger_mark_of(AL_NONE, S_DRIVE, false, false, false);
    CHECK(m.cat == -1 && m.level == 0, "no alarm -> no target mark");
    CHECK(!m.side_l && !m.side_r && !m.rear, "no side/rear mark");

    m = danger_mark_of(AL_FCW, S_FCW_BRAKE, false, false, false);
    CHECK(m.cat == 0 && m.level == 2, "AL_FCW -> flash nearest motor");
    CHECK(!m.inlane_only, "AL_FCW not restricted to own lane");

    m = danger_mark_of(AL_PED, S_PED_BRAKE, false, false, false);
    CHECK(m.cat == 2 && m.level == 2, "AL_PED -> flash nearest pedestrian");

    m = danger_mark_of(AL_NONE, S_FCW_BRAKE, false, false, false);
    CHECK(m.cat == 0 && m.level == 1 && m.inlane_only, "light-brake -> steady, own lane only");

    m = danger_mark_of(AL_NONE, S_DRIVE, true, false, false);
    CHECK(m.side_l && !m.side_r && m.level == 0, "side left -> left mark only (no turn needed)");
    m = danger_mark_of(AL_SIDE, S_SIDE_WARN, false, true, false);
    CHECK(!m.side_l && m.side_r, "AL_SIDE + side_r -> right mark");

    m = danger_mark_of(AL_NONE, S_DRIVE, false, false, true);
    CHECK(m.rear, "rear close -> rear mark");

    m = danger_mark_of(AL_PED, S_PED_BRAKE, true, true, true);
    CHECK(m.cat == 2 && m.level == 2 && m.side_l && m.side_r && m.rear,
          "combined: ped alarm + both sides + rear all marked");
}

//------------------------------------------------------------------------------
// 斑马线: 距离足够近才触发 (比 stop 更近), 短暂减速后自动恢复; 冷却防重复
//------------------------------------------------------------------------------
static void test_zebra_slow()
{
    printf("== test_zebra_slow (斑马线短暂减速) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    Output o = run(sm, p, it, dt, 120);
    CHECK(o.state == S_DRIVE, "cruising before zebra");

    // 远处检出 (12m > zebra_near=2.5) -> 不减速; 渲染位置 = 识别距离 (直接透传)
    p.zebra_present = true; p.zebra_dist = 12.0f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "zebra far -> no slow-down");
    // 6m: 识别到即可播报(播报已提前到检出时刻), 但还没到"很接近框底" -> 仍不刹车
    p.zebra_dist = 6.0f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "6m -> still no brake (announcement only)");
    CHECK(o.zebra && o.zebra_dist > 5.9f && o.zebra_dist < 6.1f,
          "zebra drawn at detected distance (6m)");

    // 进入 2.5m 内 (很接近框底) -> 触发减速; 渲染跟随新识别距离 (无锚定残留)
    p.zebra_dist = 2.0f;
    o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_ZEBRA, "zebra very close (2m) -> S_ZEBRA");
    CHECK(o.brake_light, "brake light on");
    CHECK(o.zebra_dist > 1.9f && o.zebra_dist < 2.1f, "zebra follows new detection (2m)");

    // 通过 (框底到车下 <1.2m) -> 不画
    p.zebra_dist = 1.0f;
    o = run(sm, p, it, dt, 2);
    CHECK(!o.zebra, "passed zebra not drawn");

    // 全程不低于下限 (不停车)
    float vmin = 999.0f;
    for (int i = 0; i < 40; i++) { o = sm.tick(dt, p, it); if (o.speed < vmin) vmin = o.speed; }
    CHECK(vmin >= 14.0f, "never stops (speed stays >= floor)");

    // 减速计时结束 -> 自动恢复
    p.zebra_present = false;
    o = run(sm, p, it, dt, 60);
    CHECK(o.state == S_DRIVE, "auto resume after zebra");
    CHECK(o.speed > 20.0f, "speed recovered");

    // 冷却期内再次检出(2.2m 已达刹车距离) -> 不重复触发
    p.zebra_present = true; p.zebra_dist = 2.2f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_DRIVE, "cooldown prevents immediate re-trigger");
    p.zebra_present = false;
    run(sm, p, it, dt, 150);   // 冷却结束

    // 冷却后再近 -> 再次触发
    p.zebra_present = true; p.zebra_dist = 2.2f;
    o = run(sm, p, it, dt, 3);
    CHECK(o.state == S_ZEBRA, "zebra triggers again after cooldown");
    p.zebra_present = false;
}

//------------------------------------------------------------------------------
// 障碍物 (锥桶/水马): 与前车同构, 报警只认"跟踪特征"(真的在逼近), 阈值按锥桶尺寸折算:
//   远/中(仅框底近) 不报警 (修复"一识别到就报警"); 碰撞特征(框高>0.10且变率>0.25) 或
//   极近兜底(框底>0.90, 很贴近画面底部) -> 连续4帧确认 -> AL_OBS + 刹停; 停稳后按↑不起步;
//   消失需持续1.5s 才自动恢复 (防漏检误起步)
//------------------------------------------------------------------------------
static void test_obs_alarm()
{
    printf("== test_obs_alarm (障碍物预警: 前车同构) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    Output o = run(sm, p, it, dt, 120);
    CHECK(o.state == S_DRIVE, "cruising before obstacle");

    // 远处 (框底 0.30): 不预警不减速 ("识别到就预警" 修正)
    p.obs_bottom = 0.30f; p.obs_H = 0.05f; p.obs_dhdt = 0.0f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "far obstacle: no reaction");
    CHECK(o.alarm == AL_NONE, "far obstacle: no alarm");

    // 仅框底近 (0.60 > 0.55) 但没有逼近特征: 只标红显示, 不减速不报警
    p.obs_bottom = 0.60f; p.obs_H = 0.12f; p.obs_dhdt = 0.0f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "near-but-static: no brake action (display-only red)");
    CHECK(o.alarm == AL_NONE, "near-but-static: no alarm");
    CHECK(o.obs_level == 1, "near-but-static: display level = red");
    CHECK(o.speed > 30.0f, "near-but-static: keeps cruising");

    // 纯位置不再报警 (回归): 框底 0.75 但无框高/变化率特征 -> 不报警
    p.obs_bottom = 0.75f; p.obs_H = 0.12f; p.obs_dhdt = 0.0f;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_DRIVE, "position-only (0.75) -> NO alarm (regression)");
    CHECK(o.alarm == AL_NONE, "position-only -> no alarm");

    // 报警级-碰撞特征 (框高 0.12>0.10 且 变率 0.6>0.5): 连续4帧确认 -> AL_OBS + 刹停
    p.obs_bottom = 0.50f; p.obs_H = 0.12f; p.obs_dhdt = 0.6f;
    o = run(sm, p, it, dt, 10);
    CHECK(o.alarm == AL_OBS, "collision signature -> AL_OBS (前方障碍物)");
    CHECK(o.brake_light, "brake light on");
    o = run(sm, p, it, dt, 150);
    CHECK(o.state == S_STOP, "obstacle alarm -> full stop");
    CHECK(o.alarm == AL_OBS, "alarm kept while stopped");
    CHECK(o.speed < 0.5f, "stopped");

    // 障碍物仍在 -> 按 ↑ 不允许起步 (保持停稳)
    it.go_cmd = true;
    o = run(sm, p, it, dt, 10);
    CHECK(o.state == S_STOP, "obstacle still there -> no start");
    it.go_cmd = false;

    // 短暂漏检 (~0.66s < 1.5s): 不恢复 (防漏检误起步)
    p.obs_bottom = 0.0f; p.obs_H = 0.0f; p.obs_dhdt = 0.0f;
    o = run(sm, p, it, dt, 20);
    CHECK(o.state == S_STOP, "brief dropout: still stopped (no false resume)");

    // 持续消失 -> 1.5s 后自动恢复
    o = run(sm, p, it, dt, 40);
    CHECK(o.state == S_DRIVE, "obstacle gone 1.5s -> auto resume");
    CHECK(o.alarm == AL_NONE, "alarm cleared");

    // 极近兜底 (框底 0.92 > 0.90): 报警级 (已贴到车头, 防静止/慢速不报)
    p.obs_bottom = 0.92f; p.obs_H = 0.16f; p.obs_dhdt = 0.0f;
    o = run(sm, p, it, dt, 8);
    CHECK(o.alarm == AL_OBS, "very-close (bottom>0.90) -> AL_OBS");

    // 停稳保持门槛 90% (用户定): 停稳后 0.80 (<0.90) 不保持报警; 0.95 (>=0.90) 保持
    {
        StateMachine sm2; Percept q; Intent i2;
        q.tl_color = TL_GREEN; q.has_lanes = true;
        q.lane_type[0] = LT_DASHED; q.lane_type[1] = LT_DASHED;
        run(sm2, q, i2, dt, 60);
        i2.stop_cmd = true;
        Output o2 = run(sm2, q, i2, dt, 3);
        CHECK(o2.state == S_STOP, "keep test: stopped");
        q.obs_bottom = 0.80f; q.obs_H = 0.12f; q.obs_dhdt = 0.0f;
        o2 = run(sm2, q, i2, dt, 10);
        CHECK(o2.alarm == AL_NONE, "stopped + bottom 0.80 (<0.90): no keep alarm");
        q.obs_bottom = 0.95f;
        o2 = run(sm2, q, i2, dt, 8);
        CHECK(o2.alarm == AL_OBS, "stopped + bottom 0.95 (>=0.90): keep alarm");
    }
}

//------------------------------------------------------------------------------
// 障碍物入带判定 (全像素): 回归"像素 vs 归一化"单位混用 bug
//   车道带用像素 [500, 780], 画面高 720
//------------------------------------------------------------------------------
static void test_obs_admit_px()
{
    printf("== test_obs_admit_px (障碍物入带判定: 像素单位) ==\n");
    const float H = 720.0f, BL = 500.0f, BR = 780.0f;

    // 回归用例: 车道内锥桶 (cx 像素 640) 必须纳入
    CHECK(obs_admit_px(640, 500, 45, H, BL, BR), "in-lane cone admitted (px units)");
    // 带外(左/右)
    CHECK(!obs_admit_px(400, 500, 45, H, BL, BR), "left of band -> reject");
    CHECK(!obs_admit_px(900, 500, 45, H, BL, BR), "right of band -> reject");
    // 太远/太小
    CHECK(!obs_admit_px(640, 300, 20, H, BL, BR), "too small -> reject");
    // 已到车下(通过)
    CHECK(!obs_admit_px(640, 680, 60, H, BL, BR), "passed (bottom low) -> reject");
}

//------------------------------------------------------------------------------
// 规划路线纯函数: 选绕行方向 / S 形偏移需求
//------------------------------------------------------------------------------
static void test_route_plan()
{
    printf("== test_route_plan (路线规划纯函数) ==\n");
    float tx = 0.0f;
    // 障碍居中(左右空隙都是 28): 偏向右绕
    CHECK(route_avoid_side(220, 12, 180, 260, 10, 4, true, true, &tx) == 1, "centered -> weave right");
    CHECK(tx > 220.0f, "target right of the obstacle");
    // 障碍偏右(右侧放不下) -> 向左绕
    CHECK(route_avoid_side(245, 12, 180, 260, 10, 4, true, true, &tx) == -1, "right-of-center -> weave left");
    CHECK(tx < 245.0f, "target left of the obstacle");
    // 左侧不可借(实线) -> 向右
    CHECK(route_avoid_side(230, 12, 180, 260, 10, 4, false, true, &tx) == 1, "left solid -> weave right");
    // 两侧都不可借 -> 0 (路线截断)
    CHECK(route_avoid_side(220, 12, 180, 260, 10, 4, false, false, &tx) == 0, "both blocked -> truncate");
    // 空隙不足(障碍太宽) -> 0
    CHECK(route_avoid_side(220, 45, 180, 260, 10, 4, true, true, &tx) == 0, "gap too small -> truncate");

    // S 形偏移需求: 障碍行满幅 / 窗口外 0 / 窗口内平滑
    CHECK(fabsf(route_offset_demand(80, 80, -30, 26) + 30.0f) < 0.01f, "peak at block row");
    CHECK(fabsf(route_offset_demand(110, 80, -30, 26)) < 0.01f, "outside window -> 0");
    const float mid = route_offset_demand(90, 80, -30, 26);
    CHECK(mid < 0.0f && mid > -30.0f, "smooth ramp inside window");
}

//------------------------------------------------------------------------------
// 融合抑制: 同一物体判定 (锥桶/水马 覆盖的 COCO 框丢弃; 大车套小锥桶不误删)
//------------------------------------------------------------------------------
static void test_boxes_same_object()
{
    printf("== test_boxes_same_object (融合抑制) ==\n");
    CHECK(boxes_same_object(BoxI{100, 400, 40, 120}, BoxI{102, 430, 36, 80}),
          "person-on-cone (similar size) -> same object");
    CHECK(!boxes_same_object(BoxI{80, 300, 200, 200}, BoxI{150, 430, 36, 80}),
          "big car containing cone -> NOT same (keep car)");
    CHECK(!boxes_same_object(BoxI{100, 400, 40, 120}, BoxI{500, 400, 40, 120}),
          "far apart -> not same");
}

//------------------------------------------------------------------------------
// 红绿灯 2/4 水平闸: 只认画面水平中间 2/4 (防路侧红色物/邻道灯误报)
//------------------------------------------------------------------------------
static void test_tl_gate()
{
    printf("== test_tl_gate (红绿灯 水平闸 0.15~0.85 放宽版) ==\n");
    CHECK(!tl_cx_ok(0.14f * 1280, 1280), "far-left 0.14 rejected");
    CHECK(tl_cx_ok(0.16f * 1280, 1280), "left 0.16 accepted (was rejected by old 0.25 gate)");
    CHECK(tl_cx_ok(0.30f * 1280, 1280), "left-middle accepted");
    CHECK(tl_cx_ok(0.50f * 1280, 1280), "center accepted");
    CHECK(tl_cx_ok(0.70f * 1280, 1280), "right-middle accepted");
    CHECK(tl_cx_ok(0.84f * 1280, 1280), "right 0.84 accepted (was rejected by old 0.75 gate)");
    CHECK(!tl_cx_ok(0.86f * 1280, 1280), "far-right 0.86 rejected");
}

//------------------------------------------------------------------------------
// "加速中" UI 迟滞: 限速调节 (速率=8) 不触发; 真加速(油门)触发; 边界不闪烁
//------------------------------------------------------------------------------
static void test_accel_ui()
{
    printf("== test_accel_ui (加速中迟滞) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;

    // 巡航稳态: 不显示
    Output o = run(sm, p, it, dt, 200);
    CHECK(!o.accel_ui, "cruise: no ACCEL");

    // 限速 40 (目标 37, 调节速率 8): 从 40 缓降 -> 不触发 (根因: 8 与阈值 8 撞车)
    p.speed_limit = 40;
    int flips = 0; bool last = o.accel_ui;
    for (int i = 0; i < 200; i++)
    {
        o = sm.tick(dt, p, it);
        if (o.accel_ui != last) { flips++; last = o.accel_ui; }
    }
    CHECK(flips == 0, "speed-limit regulation: ACCEL never flickers");

    // 油门加速 -> 触发
    it.accel_cmd = true;
    o = run(sm, p, it, dt, 30);
    CHECK(o.accel_ui, "throttle: ACCEL shows");
    it.accel_cmd = false;
    o = run(sm, p, it, dt, 30);
    CHECK(!o.accel_ui, "release: ACCEL clears");
}

//------------------------------------------------------------------------------
// 红灯停车 -> 变绿自动恢复; 红灯信号丢失(S_STOP) -> 重新识别绿灯也能自动恢复
//------------------------------------------------------------------------------
static void test_red_green_resume()
{
    printf("== test_red_green_resume (红灯->绿灯恢复) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;   // 实线 -> 会刹停

    p.tl_color = TL_GREEN;
    Output o = run(sm, p, it, dt, 60);
    CHECK(o.state == S_DRIVE, "driving green");
    p.tl_color = TL_RED;
    o = run(sm, p, it, dt, 300);
    CHECK(o.state == S_RED_STOP, "red -> stopped (RED_STOP)");
    CHECK(o.speed < 0.5f, "stopped at red");

    // 变绿 -> 自动恢复 (不用按键)
    p.tl_color = TL_GREEN;
    o = run(sm, p, it, dt, 40);   // 1.0s 绿确认
    CHECK(o.state == S_DRIVE, "green -> auto resume from RED_STOP");
    CHECK(o.speed > 1.0f, "moving again");

    // 再停一次, 红灯信号丢失 -> 冷却一会后自动恢复行驶 (不用等绿灯/按键)
    p.tl_color = TL_RED;
    o = run(sm, p, it, dt, 300);
    CHECK(o.state == S_RED_STOP, "stopped again");
    p.tl_color = TL_UNKNOWN;
    o = run(sm, p, it, dt, 20);        // 远远未到锁存超时
    CHECK(o.state == S_RED_STOP, "signal lost: latch hold");
    o = run(sm, p, it, dt, 220);       // 累计 ~8s: 锁存5s超时 + 1s 冷却 -> 恢复
    CHECK(o.state == S_DRIVE, "signal lost -> auto resume after latch+cooldown");
    CHECK(o.speed > 1.0f, "moving again after signal lost");
}

static void test_lane_switch_at_red()
{
    printf("== test_lane_switch_at_red (红灯减速/停稳中 1/2/3 换道选灯) ==\n");
    StateMachine sm;
    Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN;
    p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 60);

    // 红 + 实线 -> 减速/停稳; 期间按 1 必须换道 (原来只在 S_DRIVE 处理 -> 按键被吞)
    p.tl_color = TL_RED;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
    Output o = run(sm, p, it, dt, 45);
    CHECK(o.state == S_DECEL || o.state == S_RED_STOP, "red -> decel/stop");
    it.lane_req = 1;
    o = run(sm, p, it, dt, 2);
    CHECK(o.ego_lane == 1, "lane_req honoured while braking (was swallowed)");
    CHECK(o.arrow == AR_LEFT, "switch left -> left arrow blinks");
    it.lane_req = 0;

    // 停稳红灯中按 3 -> 右道 + 右箭头; 新道仍红 -> 保持停车
    o = run(sm, p, it, dt, 200);
    CHECK(o.state == S_RED_STOP, "red -> stopped");
    it.lane_req = 3;
    o = run(sm, p, it, dt, 2);
    CHECK(o.ego_lane == 3, "lane_req honoured while RED_STOP (was swallowed)");
    CHECK(o.arrow == AR_RIGHT, "switch right -> right arrow blinks");
    it.lane_req = 0;
    o = run(sm, p, it, dt, 30);
    CHECK(o.state == S_RED_STOP, "new lane still red -> stays stopped");

    // 所选车道变绿 -> 自动恢复行驶 (演示"选灯/切换道路")
    p.tl_color = TL_GREEN;
    o = run(sm, p, it, dt, 220);
    CHECK(o.state == S_DRIVE, "selected lane green -> auto resume");
}

static void test_junction_dispatch()
{
    printf("== test_junction_dispatch (绿灯停稳后按车道分流: 1左转/2直行/3右转) ==\n");
    const float dt = 0.033f;

    // 车道2 (默认): 绿灯 -> 直行
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 30);
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 260);
        CHECK(o.state == S_RED_STOP, "lane2: stopped at red");
        p.tl_color = TL_GREEN;
        o = run(sm, p, it, dt, 240);
        CHECK(o.state == S_DRIVE, "lane2 green -> straight (S_DRIVE)");
    }

    // 无 junc_cmd (M2 等正常路径老行为): 车道1 绿灯也直行 (不左转)
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 30);
        it.lane_req = 1; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 260);
        CHECK(o.state == S_RED_STOP, "no junc: lane1 stopped at red");
        p.tl_color = TL_GREEN;
        o = run(sm, p, it, dt, 240);
        CHECK(o.state == S_DRIVE, "no junc_cmd -> green straight (M2 old behavior)");
    }

    // 车道1: 绿灯 -> S_JUNC_L (决策帧 state=14) -> 完成后回行驶, 车道保持 1
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;    // M3/3D 专属分流
        p.tl_color = TL_RED; p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 30);
        it.lane_req = 1; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 260);
        CHECK(o.state == S_RED_STOP, "lane1: stopped at red");
        CHECK(o.ego_lane == 1, "lane1 set");
        p.tl_color = TL_GREEN;
        bool saw = false;
        for (int i = 0; i < 70; i++) { o = sm.tick(dt, p, it); if (o.state == S_JUNC_L) { saw = true; break; } }
        CHECK(saw, "lane1 green -> JUNC_L (turn frame 14, distinct from lane change)");
        CHECK(o.arrow == AR_LEFT, "JUNC_L arrow left");
        CHECK(o.turn_cmd == 1, "JUNC_L left light command");
        int blink = 0;
        bool on_at_6s = false;
        for (int i = 0; i < 330; i++)
        {
            o = sm.tick(dt, p, it);
            if (o.state == S_JUNC_L && o.turn_sig[0]) blink++;
            if (i == 180) on_at_6s = (o.state == S_JUNC_L && o.turn_cmd == 1);  // ~6s
        }
        CHECK(blink > 0, "JUNC_L left signal blinks");
        CHECK(on_at_6s, "JUNC_L light still on at 6s (10s hold)");
        CHECK(o.state == S_DRIVE, "JUNC_L completes after 10s -> DRIVE");
        CHECK(o.ego_lane == 1, "junction turn: lane unchanged (no shift)");
    }

    // 车道3: 绿灯 -> S_JUNC_R (决策帧 state=15)
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;    // M3/3D 专属分流
        p.tl_color = TL_RED; p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 30);
        it.lane_req = 3; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 260);
        CHECK(o.state == S_RED_STOP, "lane3: stopped at red");
        p.tl_color = TL_GREEN;
        bool saw = false;
        for (int i = 0; i < 70; i++) { o = sm.tick(dt, p, it); if (o.state == S_JUNC_R) { saw = true; break; } }
        CHECK(saw, "lane3 green -> JUNC_R (turn frame 15)");
        CHECK(o.arrow == AR_RIGHT, "JUNC_R arrow right");
        CHECK(o.turn_cmd == 2, "JUNC_R right light command");
        bool left_early = false;
        for (int i = 0; i < 200; i++) { o = sm.tick(dt, p, it); if (o.state != S_JUNC_R) left_early = true; }
        CHECK(!left_early, "JUNC_R holds 10s (not ending at 3s)");
        CHECK(o.turn_cmd == 2, "JUNC_R right light still on at ~6.6s");
        for (int i = 0; i < 150; i++) o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE, "JUNC_R completes after 10s -> DRIVE");
    }

    // 车道2 + junc_cmd: 绿灯 -> S_JUNC_S 路口直行 (决策帧 state=16), 不打灯, 完成后回行驶
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;    // M3/3D 专属分流
        p.tl_color = TL_RED; p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 30);
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 260);
        CHECK(o.state == S_RED_STOP, "lane2: stopped at red");
        p.tl_color = TL_GREEN;
        bool saw = false;
        for (int i = 0; i < 70; i++) { o = sm.tick(dt, p, it); if (o.state == S_JUNC_S) { saw = true; break; } }
        CHECK(saw, "lane2 green + junc -> JUNC_S (straight frame 16)");
        CHECK(o.arrow == AR_STRAIGHT, "JUNC_S arrow straight");
        CHECK(o.turn_cmd == 0, "JUNC_S no turn light");
        int blink = 0;
        for (int i = 0; i < 120; i++) { o = sm.tick(dt, p, it); if (o.state == S_JUNC_S && (o.turn_sig[0] || o.turn_sig[1])) blink++; }
        CHECK(blink == 0, "JUNC_S no blink");
        CHECK(o.state == S_DRIVE, "JUNC_S completes -> DRIVE");
        CHECK(o.ego_lane == 2, "JUNC_S lane unchanged (no shift)");
    }
}

static void test_auto_lane_change()
{
    printf("== test_auto_lane_change (3D 报警后避让变道) ==\n");
    const float dt = 0.033f;
    Thresh th;

    // 纯函数: 前车"贴脸过近"(框底>=97%+碰带) + 两侧合法 -> 优先向右; 右侧有车 -> 左; 两侧都堵 -> 不变
    {
        Percept p;
        p.front_inlane = true; p.front_bottom = 0.98f; p.front_band_ov = 0.30f; p.front_H = 0.25f;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        CHECK(auto_lane_change_dir(p, 2, th, false) == 2, "close_hard + both ok -> right");
        p.side_veh[1] = true;
        CHECK(auto_lane_change_dir(p, 2, th, false) == 1, "right has car -> left");
        p.side_veh[0] = true;
        CHECK(auto_lane_change_dir(p, 2, th, false) == 0, "both sides blocked -> none");
    }
    // 纯函数: 障碍物"报警确认"触发 + 实线挡侧
    {
        Percept p;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_DASHED;
        CHECK(auto_lane_change_dir(p, 2, th, true) == 2, "obs alarm + left solid -> right");
        p.lane_type[1] = LT_SOLID;
        CHECK(auto_lane_change_dir(p, 2, th, true) == 0, "obs alarm + both solid -> none");
    }
    // 纯函数: 未报警/未贴脸 -> 0; 旧提前量(0.85)不再触发 ("先报警后变道")
    {
        Percept p;
        CHECK(auto_lane_change_dir(p, 2, th, false) == 0, "no alarm/close -> none");
        p.front_inlane = true; p.front_bottom = 0.85f; p.front_band_ov = 0.30f;
        CHECK(auto_lane_change_dir(p, 2, th, false) == 0, "old early trigger (0.85) -> no longer fires");
    }
    // 纯函数: 道路边界规则 (按当前车道; 进 3D 时 = 设定的起始车道)
    {
        Percept p;
        p.front_inlane = true; p.front_bottom = 0.98f; p.front_band_ov = 0.30f; p.front_H = 0.25f;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        CHECK(auto_lane_change_dir(p, 1, th, false) == 2, "lane1: left is boundary -> only RIGHT");
        CHECK(auto_lane_change_dir(p, 3, th, false) == 1, "lane3: right is boundary -> only LEFT");
        p.side_veh[1] = true;
        CHECK(auto_lane_change_dir(p, 1, th, false) == 0, "lane1: right blocked -> stay (no boundary violation)");
    }

    // 集成: 前车贴脸 -> 先"前方车辆过近"(刹车状态) -> 延迟后避让变道 -> 绕开后回行驶
    {
        StateMachine sm; Percept p; Intent it;
        it.auto_lane_cmd = true;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        CHECK(sm.tick(dt, p, it).state == S_DRIVE, "cruise before blocker");
        p.front_inlane = true; p.front_bottom = 0.98f; p.front_band_ov = 0.30f; p.front_H = 0.25f;
        Output o = sm.tick(dt, p, it);              // 第1帧: 贴脸触发 -> 进入刹车(语音"前方车辆过近"边沿)
        CHECK(o.state == S_FCW_BRAKE, "close_hard first -> FCW_BRAKE (voice 前方车辆过近)");
        o = sm.tick(dt, p, it);                     // 第2帧: 触发后立即避让
        CHECK(o.state == S_TURN_R, "trigger -> immediate evade S_TURN_R");
        o = sm.tick(dt, p, it);                     // 第3帧: 转向输出 (turn_cmd 由变道状态产生)
        CHECK(o.turn_cmd == 2, "evade right blinker on");
        p.front_inlane = false; p.front_bottom = 0.0f; p.front_H = 0.0f; p.front_band_ov = 0.0f;
        o = run(sm, p, it, dt, 120);
        sm.on_lane_event(1, 0, 3);                  // M0 变道完成
        o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE, "evade completes -> DRIVE");
        CHECK(o.ego_lane == 3, "lane moved to 3");
    }

    // 集成: 障碍物 -> 先 AL_OBS 报警 -> 延迟后避让变道 (先报警后变道)
    {
        StateMachine sm; Percept p; Intent it;
        it.auto_lane_cmd = true;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        p.obs_H = 0.12f; p.obs_bottom = 0.95f;
        Output o = sm.tick(dt, p, it);              // 第1帧: 报警级(确认中)
        CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_NONE, "obs: confirming window (point-brake)");
        o = run(sm, p, it, dt, 2);                  // 第2-3帧: 仍在确认
        CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_NONE, "obs: still confirming");
        o = sm.tick(dt, p, it);                     // 第4帧: 报警确认(AL_OBS) -> 同帧立即变道
        CHECK(o.alarm == AL_OBS, "obs: alarm fires (AL_OBS)");
        CHECK(o.state == S_TURN_R, "obs: trigger -> immediate evade (same frame)");
        p.obs_H = 0.0f; p.obs_bottom = 0.0f;
        o = run(sm, p, it, dt, 120);
        sm.on_lane_event(1, 0, 3);                  // M0 变道完成
        o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE && o.ego_lane == 3, "obs: evade completes lane3");
    }

    // 回归: 3D 自动变道开启时, 空格仍能停车 (旧版"自动变道"分支排前把 stop_cmd 吃掉 -> bug)
    {
        StateMachine sm; Percept p; Intent it;
        it.auto_lane_cmd = true;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        it.stop_cmd = true;
        Output o = run(sm, p, it, dt, 3);
        CHECK(o.state == S_STOP, "space stop works with auto-lane on (bug fixed)");
    }
}

// 障碍物来源标记 (obs_danger): 确认窗口/报警保持期间为 1 -> 语音端抑制"前车过近"误播;
//   车辆来源(贴脸点刹) 为 0 -> "前车过近"照常播; 红灯停稳障碍确认窗口不再误发 AL_FCW
static void test_voice_obs_source_flag()
{
    printf("== test_voice_obs_source_flag (障碍物确认窗口不误播'前车过近') ==\n");
    const float dt = 0.033f;

    // 1) 障碍物报警级入场 (框底>0.90 极近兜底): 前3帧为确认窗口
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN;
        p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 60);                 // 到巡航 (v>2 才走极近兜底)
        p.obs_H = 0.12f;
        p.obs_dhdt = 0.0f;                      // 只靠极近兜底, 不靠变化率
        p.obs_bottom = 0.95f;                   // > obs_close_bottom (0.90)
        Output o = sm.tick(dt, p, it);          // 确认窗口第1帧
        CHECK(o.state == S_FCW_BRAKE, "obs alarm-level -> FCW_BRAKE (先点刹)");
        CHECK(o.obs_danger, "window: obs_danger=1 (语音端抑制'前车过近')");
        CHECK(o.alarm == AL_NONE, "window: 不占报警通道");
        o = run(sm, p, it, dt, 2);              // 第2-3帧
        CHECK(o.alarm == AL_NONE && o.obs_danger, "still confirming: alarm none, obs_danger held");
        o = sm.tick(dt, p, it);                 // 第4帧 -> 确认
        CHECK(o.alarm == AL_OBS, "confirmed -> AL_OBS (前方障碍物)");
        CHECK(o.obs_danger, "alarm hold: obs_danger still 1");
    }

    // 2) 对照: 前车贴脸 (车辆来源) -> obs_danger=0, "前车过近"该播
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN;
        p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 60);
        p.front_H = 0.25f;                      // > close_H (0.20): 满足贴脸框高
        p.front_bottom = 0.98f;                 // >= close_bottom (0.90)
        p.front_band_ov = 0.30f;                // >= fcw_band_ov (0.06)
        p.front_inlane = true;
        Output o = run(sm, p, it, dt, 3);
        CHECK(o.state == S_FCW_BRAKE, "vehicle too close -> FCW_BRAKE");
        CHECK(!o.obs_danger, "vehicle source: obs_danger=0 (允许播'前车过近')");
        CHECK(o.alarm == AL_NONE, "vehicle too close: 无报警通道");
    }

    // 3) 红灯停稳 + 障碍物确认窗口: 不再误发 AL_FCW("前车危险"); 确认后 AL_OBS
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_RED;
        p.has_lanes = true;
        p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;
        run(sm, p, it, dt, 40);                 // 红灯确认 + 减速
        Output o = run(sm, p, it, dt, 120);     // 停稳
        CHECK(o.state == S_RED_STOP, "setup: stopped at red");
        p.obs_H = 0.12f;
        p.obs_bottom = 0.95f;
        o = sm.tick(dt, p, it);                 // 确认窗口第1帧 (停稳保持 keep 级)
        CHECK(o.alarm == AL_NONE, "red-stop obs window: NOT AL_FCW (不误播'前车危险')");
        CHECK(o.obs_danger, "red-stop obs window: obs_danger=1");
        o = run(sm, p, it, dt, 3);              // 第2-4帧 -> 确认
        CHECK(o.alarm == AL_OBS, "red-stop obs confirmed -> AL_OBS (前方障碍物)");
    }
}

//==============================================================================
// 3D 锥桶闪断场景 (用户实车反馈: 识别闪断 / 滴3下不变道 / 刹停后不绕)
//==============================================================================
static void test_obs_flicker_3d_evade()
{
    printf("== test_obs_flicker_3d_evade (3D: 锥桶闪断 -> 报警1次即变道, 不刹停) ==\n");
    StateMachine sm; Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN; p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 30);                         // 巡航 S_DRIVE
    it.auto_lane_cmd = true;                        // M3/3D

    bool saw_turn = false, saw_stop = false;
    int alarm_rises = 0; bool prev_alarm = false;
    for (int c = 0; c < 12 && !saw_turn; ++c)
    {
        // 闪烁模式: 2帧有 -> 1帧无 (真实漏检节奏)
        for (int f = 0; f < 3; ++f)
        {
            const bool has = (f < 2);
            p.obs_H = has ? 0.12f : 0.0f;
            p.obs_dhdt = has ? 0.30f : 0.0f;
            p.obs_bottom = has ? (0.60f + 0.03f * c + 0.01f * f) : 0.0f;
            Output o = sm.tick(dt, p, it);
            const bool al = (o.alarm == AL_OBS);
            if (al && !prev_alarm) alarm_rises++;
            prev_alarm = al;
            if (o.state == S_STOP) saw_stop = true;
            if (o.state == S_TURN_L || o.state == S_TURN_R) { saw_turn = true; break; }
        }
    }
    CHECK(saw_turn, "3D 闪断: 报警后必须变道 (不能只刹停)");
    CHECK(!saw_stop, "3D 闪断: 不应刹停");
    CHECK(alarm_rises == 1, "3D 闪断: 报警只上升1次 (不滴3下)");
}

static void test_obs_stopped_evade_3d()
{
    printf("== test_obs_stopped_evade_3d (3D: 刹停后锥桶仍在+旁侧可走 -> 自动起步绕行) ==\n");
    StateMachine sm; Percept p; Intent it;
    const float dt = 0.033f;
    p.tl_color = TL_GREEN; p.has_lanes = true;
    p.lane_type[0] = LT_SOLID; p.lane_type[1] = LT_SOLID;   // 两侧实线: 无法变道
    run(sm, p, it, dt, 30);
    it.auto_lane_cmd = true;
    p.obs_H = 0.25f; p.obs_dhdt = 0.50f; p.obs_bottom = 0.95f;
    Output o = run(sm, p, it, dt, 220);
    CHECK(o.state == S_STOP, "3D: 无法变道时刹停");

    p.lane_type[1] = LT_DASHED;                     // 右侧放行
    bool saw_turn = false;
    for (int i = 0; i < 90; ++i)
    {
        o = sm.tick(dt, p, it);
        if (o.state == S_TURN_L || o.state == S_TURN_R) { saw_turn = true; break; }
    }
    CHECK(saw_turn, "3D: 停稳后自动起步绕行 (S_TURN)");
    o = sm.tick(dt, p, it);                         // 下一帧: 转向输出
    CHECK(o.arrow == AR_RIGHT, "3D: 优先向右绕行");

    p.obs_H = 0.0f; p.obs_dhdt = 0.0f; p.obs_bottom = 0.0f;  // 绕过, 锥桶离开视野
    o = run(sm, p, it, dt, 140);
    sm.on_lane_event(1, 0, 3);                        // M0 变道完成
    o = sm.tick(dt, p, it);
    CHECK(o.ego_lane == 3, "3D: 绕行后车道=3");
    CHECK(o.state == S_DRIVE, "3D: 绕行完成回行驶");

    // 对照组: 非3D 不自动起步绕行 (行为不变)
    {
        StateMachine sm2; Percept p2; Intent it2;
        p2.tl_color = TL_GREEN; p2.has_lanes = true;
        p2.lane_type[0] = LT_SOLID; p2.lane_type[1] = LT_SOLID;
        run(sm2, p2, it2, dt, 30);
        p2.obs_H = 0.25f; p2.obs_dhdt = 0.50f; p2.obs_bottom = 0.95f;
        run(sm2, p2, it2, dt, 220);
        p2.lane_type[1] = LT_DASHED;
        o = run(sm2, p2, it2, dt, 90);
        CHECK(o.state == S_STOP, "非3D: 刹停后保持 (行为不变)");
    }
}

//==============================================================================
// 道路边界 / 斑马线起步分流 (用户定)
//==============================================================================
static void test_turn_boundary_block()
{
    printf("== test_turn_boundary_block (最右不能右变道 / 最左不能左变道) ==\n");
    const float dt = 0.033f;
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.lane_req = 3; run(sm, p, it, dt, 2); it.lane_req = 0;
        it.turn_req = 2;
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_BLOCKED, "lane3 + right -> BLOCKED (right boundary)");
    }
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.lane_req = 1; run(sm, p, it, dt, 2); it.lane_req = 0;
        it.turn_req = 1;
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_BLOCKED, "lane1 + left -> BLOCKED (left boundary)");
    }
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.turn_req = 2;
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_TURN_R, "lane2 + right -> allowed (not boundary)");
    }
}

static void test_solid_active_block()
{
    printf("== test_solid_active_block (识别到红绿灯 -> 实线, M3 禁止变道; M2 不变) ==\n");
    const float dt = 0.033f;
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.tl_color = TL_UNKNOWN; p.tl_seen = true; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.turn_req = 2;
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_BLOCKED, "M3: TL seen -> solid -> lane change blocked");
    }
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.tl_color = TL_UNKNOWN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.turn_req = 2;
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_TURN_R, "M3: no TL -> lane change allowed");
    }
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.tl_seen = true; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.turn_req = 2;
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_TURN_R, "M2: unchanged (solid block only M3)");
    }
}

static void test_zebra_lane_dispatch()
{
    printf("== test_zebra_lane_dispatch (无红绿灯: 斑马线减速后按车道 左/直/右) ==\n");
    const float dt = 0.033f;
    for (int lane = 1; lane <= 3; ++lane)
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        if (lane != 2) { it.lane_req = lane; run(sm, p, it, dt, 2); it.lane_req = 0; }
        p.zebra_present = true; p.zebra_dist = 2.0f;
        run(sm, p, it, dt, 5);                     // 进入 S_ZEBRA
        p.zebra_present = false;
        Output o = run(sm, p, it, dt, 60);         // 减速结束 -> 按车道分流
        const int expect = (lane == 1) ? S_JUNC_L : (lane == 3) ? S_JUNC_R : S_JUNC_S;
        char msg[160];
        snprintf(msg, sizeof(msg), "lane%d: zebra end -> %s", lane,
                 (lane == 1) ? "JUNC_L" : (lane == 3) ? "JUNC_R" : "JUNC_S");
        CHECK(o.state == expect, msg);
    }
    // 对照: M2 (junc_cmd=false) -> 减速结束回 DRIVE (行为不变)
    {
        StateMachine sm; Percept p; Intent it;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        p.zebra_present = true; p.zebra_dist = 2.0f;
        run(sm, p, it, dt, 5);
        p.zebra_present = false;
        Output o = run(sm, p, it, dt, 60);
        CHECK(o.state == S_DRIVE, "M2 (no junc): zebra end -> DRIVE (unchanged)");
    }
}

//==============================================================================
// 路口分流: 斑马线 + 绿灯/红灯; 绿灯无斑马线; 减速中变绿
//==============================================================================
static void test_junction_light_flow()
{
    printf("== test_junction_light_flow (斑马线/绿灯/红灯 -> 按车道分流) ==\n");
    const float dt = 0.033f;

    // A. 斑马线减速中已识别绿灯 -> 按车道 JUNC
    for (int lane = 1; lane <= 3; ++lane)
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        if (lane != 2) { it.lane_req = lane; run(sm, p, it, dt, 2); it.lane_req = 0; }
        p.zebra_present = true; p.zebra_dist = 2.0f; p.tl_color = TL_GREEN;
        Output o = run(sm, p, it, dt, 10);
        CHECK(o.state == S_ZEBRA, "zebra + green: in S_ZEBRA");
        const int expect = (lane == 1) ? S_JUNC_L : (lane == 3) ? S_JUNC_R : S_JUNC_S;
        bool saw = false;
        for (int i = 0; i < 120; ++i) { o = sm.tick(dt, p, it); if (o.state == expect) { saw = true; break; } }
        CHECK(saw, "green during zebra -> JUNC by lane");
        CHECK(o.turn_cmd == ((lane == 1) ? 1 : (lane == 3) ? 2 : 0), "JUNC light command");
        CHECK(o.arrow == ((lane == 1) ? AR_LEFT : (lane == 3) ? AR_RIGHT : AR_STRAIGHT), "JUNC arrow");
    }

    // B. 斑马线减速结束回 DRIVE 后才识别绿灯 -> 仍按车道分流
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.lane_req = 3; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.zebra_present = true; p.zebra_dist = 2.0f; p.tl_color = TL_UNKNOWN;
        run(sm, p, it, dt, 5);
        p.zebra_present = false;
        Output o = run(sm, p, it, dt, 60);
        CHECK(o.state == S_JUNC_R, "zebra end no light -> JUNC_R (M3)");
        o = run(sm, p, it, dt, 330);                 // 无灯 JUNC 10s -> DRIVE
        CHECK(o.state == S_DRIVE, "no-light JUNC completes -> DRIVE");
        p.tl_color = TL_GREEN;
        o = run(sm, p, it, dt, 40);
        CHECK(o.state == S_JUNC_R, "green after zebra in DRIVE -> JUNC_R");
        CHECK(o.turn_cmd == 2, "JUNC_R light after late green");
    }

    // C. 斑马线后红灯 -> 停稳; 绿灯 -> 分流
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.lane_req = 3; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.zebra_present = true; p.zebra_dist = 2.0f; p.tl_color = TL_UNKNOWN;
        run(sm, p, it, dt, 5);
        p.zebra_present = false;
        p.tl_color = TL_RED;
        bool stopped = false; Output o;
        for (int i = 0; i < 300; ++i) { o = sm.tick(dt, p, it); if (o.state == S_RED_STOP) { stopped = true; break; } }
        CHECK(stopped, "zebra + red -> RED_STOP");
        p.tl_color = TL_GREEN;
        o = run(sm, p, it, dt, 40);                  // 等滑窗确认绿灯 (红窗口 1.2s)
        CHECK(o.state == S_JUNC_R, "red -> green -> JUNC_R");
    }

    // D. 红灯减速中变绿 (未停稳) -> 分流
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        p.tl_color = TL_UNKNOWN;
        run(sm, p, it, dt, 30);                      // 先到巡航速度 (车不是静止起步)
        p.tl_color = TL_RED;
        Output o = run(sm, p, it, dt, 30);
        CHECK(o.state == S_DECEL, "red -> DECEL");
        it.lane_req = 1; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.tl_color = TL_GREEN;
        o = run(sm, p, it, dt, 40);                  // 等滑窗确认绿灯
        CHECK(o.state == S_JUNC_L, "green during DECEL (not stopped) -> JUNC_L");
        CHECK(o.turn_cmd == 1, "JUNC_L light during decel green");
    }

    // E. M3 绿灯、无斑马线 -> 分流
    {
        StateMachine sm; Percept p; Intent it;
        it.junc_cmd = true;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 30);
        it.lane_req = 3; run(sm, p, it, dt, 2); it.lane_req = 0;
        p.tl_color = TL_GREEN;
        Output o = run(sm, p, it, dt, 10);
        CHECK(o.state == S_JUNC_R, "M3 green no zebra -> JUNC_R");
    }

    // F. M2 (junc_cmd=false) 绿灯、无斑马线 -> 仍直行
    {
        StateMachine sm; Percept p; Intent it;
        p.has_lanes = true; p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        p.tl_color = TL_GREEN;
        Output o = run(sm, p, it, dt, 30);
        CHECK(o.state == S_DRIVE, "M2 green no junc -> DRIVE (unchanged)");
    }
}

//==============================================================================
// M0 上行 (0x81) 帧解析
//==============================================================================
static void test_veh_uplink()
{
    printf("== test_veh_uplink (M0 上行 0x81 帧解析) ==\n");
    static const uint8_t f1[14] = {0xAA,0x55,0x01,0x81,0x08,0xB0,0x04,0x00,0x30,0x05,0x01,0x64,0x00,0x7B};
    VehLink::Status s;
    CHECK(VehLink::parseFrame(f1, s) && s.dist_mm == 1200 && !s.l1_obj && !s.l2_obj && s.valid,
          "frame1: dist=1200 no obj");
    static const uint8_t f2[14] = {0xAA,0x55,0x02,0x81,0x08,0x52,0x03,0x00,0x12,0x05,0x01,0x65,0x00,0xD7};
    CHECK(VehLink::parseFrame(f2, s) && s.dist_mm == 850 && !s.l1_obj && s.l2_obj,
          "frame2: dist=850 L2 obj");
    static const uint8_t f3[14] = {0xAA,0x55,0x03,0x81,0x08,0xFF,0xFF,0x03,0x30,0x02,0x01,0x66,0x00,0x7A};
    CHECK(VehLink::parseFrame(f3, s) && s.dist_mm < 0 && s.laser_hold,
          "frame3: invalid dist + laser hold");
    static const uint8_t f4[14] = {0xAA,0x55,0x04,0x81,0x08,0x90,0x01,0x00,0x03,0x05,0x05,0x67,0x00,0xB8};
    CHECK(VehLink::parseFrame(f4, s) && s.dist_mm == 400 && s.l1_obj && s.l2_obj && s.adas_state == 5,
          "frame4: dist=400 both obj state=5");

    // 边界/异常帧
    auto mk = [](uint8_t seq, uint16_t dist, uint8_t lst, uint8_t io, uint8_t fl,
                 uint8_t st, uint16_t up, bool badCrc, uint8_t f[14]) {
        f[0]=0xAA; f[1]=0x55; f[2]=seq; f[3]=0x81; f[4]=0x08;
        f[5]=(uint8_t)(dist & 0xFF); f[6]=(uint8_t)(dist >> 8);
        f[7]=lst; f[8]=io; f[9]=fl; f[10]=st;
        f[11]=(uint8_t)(up & 0xFF); f[12]=(uint8_t)(up >> 8);
        f[13]=VehLink::crc8(&f[2], 11);
        if (badCrc) f[13] ^= 0x5A;
    };
    uint8_t fm[14];
    mk(0x10, 30, 0, 0x30, 0x05, 1, 7, false, fm);
    CHECK(VehLink::parseFrame(fm, s) && s.dist_mm == 30, "boundary: dist=30mm (min)");
    mk(0x11, 4000, 0, 0x30, 0x05, 1, 65535, false, fm);
    CHECK(VehLink::parseFrame(fm, s) && s.dist_mm == 4000 && s.uptime_s == 65535,
          "boundary: dist=4000mm + uptime16");
    mk(0x12, 0xFFFF, 0, 0x30, 0x05, 1, 8, false, fm);
    CHECK(VehLink::parseFrame(fm, s) && s.dist_mm < 0, "invalid: 0xFFFF even if DIST_VALID=1 -> -1");
    mk(0x13, 1200, 0, 0x30, 0x04, 1, 9, false, fm);
    CHECK(VehLink::parseFrame(fm, s) && s.dist_mm < 0, "invalid: DIST_VALID=0 -> -1");
    mk(0x14, 1200, 0, 0x30, 0x05, 1, 10, true, fm);
    CHECK(!VehLink::parseFrame(fm, s), "crc: corrupted frame rejected");
    mk(0x15, 1200, 0, 0x30, 0x04, 1, 11, false, fm);
    fm[0]=0xAB; CHECK(!VehLink::parseFrame(fm, s), "header: bad magic rejected");
    mk(0x16, 1200, 0, 0x30, 0x05, 1, 12, false, fm);
    fm[3]=0x01; CHECK(!VehLink::parseFrame(fm, s), "cmd: downlink 0x01 rejected");
    mk(0x17, 1200, 0, 0x30, 0x05, 1, 13, false, fm);
    fm[4]=0x06; CHECK(!VehLink::parseFrame(fm, s), "len: 0x06 rejected");
    CHECK(!VehLink::parseFrame(nullptr, s), "null: rejected");
}

//==============================================================================
// 激光兜底: <=0.40m 进障碍物通道; 0.20~0.40m 变道; <=0.20m 只停车; 行人优先
//==============================================================================
static void test_laser_fallback()
{
    printf("== test_laser_fallback (激光 0.40/0.20m) ==\n");
    const float dt = 1.0f / 30.0f;
    uint8_t f[14];
    auto mk = [&](uint16_t dist) {
        f[0]=0xAA; f[1]=0x55; f[2]=0x01; f[3]=0x81; f[4]=0x08;
        f[5]=(uint8_t)(dist & 0xFF); f[6]=(uint8_t)(dist >> 8);
        f[7]=0; f[8]=0x30; f[9]=0x05; f[10]=1; f[11]=0; f[12]=0;
        f[13]=VehLink::crc8(&f[2], 11);
    };
    auto laser_obs = [&](uint16_t dist) {
        mk(dist); VehLink::Status s;
        return VehLink::parseFrame(f, s) && laser_obs_trigger(s);
    };
    auto laser_evade = [&](uint16_t dist) {
        mk(dist); VehLink::Status s;
        return VehLink::parseFrame(f, s) && laser_evade_trigger(s);
    };
    CHECK(laser_obs(400),   "threshold: 400mm -> laser_obs");
    CHECK(laser_obs(150),   "threshold: 150mm -> laser_obs");
    CHECK(!laser_obs(401),  "threshold: 401mm -> no laser_obs");
    CHECK(!laser_obs(0xFFFF), "threshold: invalid -> no laser_obs");
    CHECK(laser_evade(300), "evade: 300mm (0.25~0.40)");
    CHECK(laser_evade(251), "evade: 251mm (开区间下沿)");
    CHECK(!laser_evade(250), "stop: 250mm -> no evade");
    CHECK(!laser_evade(120), "stop: 120mm -> no evade");
    CHECK(!laser_evade(400 + 1), "evade: 401mm -> no");

    // 激光解除: >0.40m; 或 超量程/无目标但模块仍在出数(STREAMING)
    {
        VehLink::Status cs; cs.valid = true;
        cs.dist_mm = 500;  CHECK(laser_clear_trigger(cs), "clear: >0.4m");
        cs.dist_mm = -1; cs.streaming = true;
        CHECK(laser_clear_trigger(cs), "clear: out-of-range + streaming");
        cs.streaming = false;
        CHECK(!laser_clear_trigger(cs), "no clear: invalid + not streaming");
        cs.streaming = true; cs.valid = false;
        CHECK(!laser_clear_trigger(cs), "no clear: link lost");
    }

    // 0.30m: 确认报警 -> 自动变道 (与视觉障碍同一通道)
    {
        StateMachine sm; Percept p; Intent it;
        it.auto_lane_cmd = true;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        p.laser_obs = laser_obs(300);
        p.laser_evade = laser_evade(300);
        Output o = sm.tick(dt, p, it);
        CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_NONE, "laser 0.30: confirming window");
        o = run(sm, p, it, dt, 2);
        CHECK(o.state == S_FCW_BRAKE && o.alarm == AL_NONE, "laser 0.30: still confirming");
        o = sm.tick(dt, p, it);
        CHECK(o.alarm == AL_OBS, "laser 0.30: alarm fires (AL_OBS)");
        CHECK(o.state == S_TURN_R, "laser 0.30: trigger -> immediate evade S_TURN_R");
        p.laser_obs = false; p.laser_evade = false;
        o = run(sm, p, it, dt, 120);
        sm.on_lane_event(1, 0, 3);                  // M0 变道完成
        o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE && o.ego_lane == 3, "laser 0.30: evade completes lane3");
    }

    // 0.15m: 只停车, 不变道; 距离回到 0.30m 后再走停稳避让
    {
        StateMachine sm; Percept p; Intent it;
        it.auto_lane_cmd = true;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        p.laser_obs = laser_obs(150);
        p.laser_evade = laser_evade(150);
        run(sm, p, it, dt, 30);
        Output o = run(sm, p, it, dt, 60);
        CHECK(o.state == S_STOP, "laser 0.15: stops (S_STOP), no lane change");
        CHECK(o.state != S_TURN_L && o.state != S_TURN_R, "laser 0.15: never turns");
        // 障碍物回到 0.30m: 已锁存 -> 保持停车, 不再绕行
        p.laser_obs = laser_obs(300);
        p.laser_evade = laser_evade(300);
        p.laser_clear = false;
        o = run(sm, p, it, dt, 60);
        CHECK(o.state == S_STOP, "laser 0.30 after red stop: latched -> no evade");
        // 必须 >0.40m 持续 0.5s 才解锁; 解锁后障碍消失确认 -> 恢复行驶 (不自动变道)
        p.laser_obs = false; p.laser_evade = false; p.laser_clear = true;
        o = run(sm, p, it, dt, 12);                   // 0.4s < 0.5s
        CHECK(o.state == S_STOP, "laser clear <0.5s: still latched");
        o = run(sm, p, it, dt, 70);                   // >0.5s 解锁 + 1.5s 障碍消失确认
        CHECK(o.state == S_DRIVE && o.ego_lane == 2, "laser clear >0.4m: resume (no auto lane)");
    }

    // 视觉确认为行人 -> 停车 (即使激光在变道窗口)
    {
        StateMachine sm; Percept p; Intent it;
        it.auto_lane_cmd = true;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        p.laser_obs = true; p.laser_evade = true;         // 0.20~0.40 窗口
        p.ped_strict = true; p.ped_H = 0.50f; p.ped_dhdt = 0.10f; p.ped_bottom = 0.90f;
        Output o = run(sm, p, it, dt, 10);
        CHECK(o.state == S_PED_BRAKE, "laser+ped: confirmed pedestrian -> PED_BRAKE");
        CHECK(o.alarm == AL_PED, "laser+ped: alarm AL_PED");
        o = run(sm, p, it, dt, 30);
        CHECK(o.state == S_STOP, "laser+ped: stopped at S_STOP");
        CHECK(o.alarm == AL_PED && o.state != S_TURN_L && o.state != S_TURN_R,
              "laser+ped: no evade while pedestrian confirmed");
    }
}

//==============================================================================
// 红外 (任一侧) 连续 2s -> 停车; 消失 0.5s 后恢复; 停车帧发 10 (M0 暂停)
//==============================================================================
static void test_ir_stop_2s()
{
    printf("== test_ir_stop_2s (红外 2s -> 停车) ==\n");
    const float dt = 1.0f / 30.0f;
    StateMachine sm; Percept p; Intent it;
    p.tl_color = TL_GREEN; p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
    run(sm, p, it, dt, 40);
    CHECK(sm.tick(dt, p, it).state == S_DRIVE, "IR: driving before");

    p.ir_active = true;
    Output o = run(sm, p, it, dt, 59);            // 1.966s
    CHECK(o.state == S_DRIVE, "IR: <2s -> no stop");
    o = run(sm, p, it, dt, 2);                    // >2s
    CHECK(o.state == S_STOP, "IR: 2s continuous -> S_STOP");

    it.go_cmd = true;
    o = run(sm, p, it, dt, 20);
    CHECK(o.state == S_STOP, "IR: go cmd ignored while latched");
    it.go_cmd = false;

    o = run(sm, p, it, dt, 60);
    CHECK(o.state == S_STOP, "IR: holds while IR active");

    p.ir_active = false;
    o = run(sm, p, it, dt, 14);                   // 0.466s
    CHECK(o.state == S_STOP, "IR: <0.5s clear -> still stopped");
    o = run(sm, p, it, dt, 2);                    // >0.5s
    CHECK(o.state == S_DRIVE, "IR: clear 0.5s -> resume");

    // 中间断一帧 -> 重新计时, 不触发
    StateMachine sm2; Percept p2; Intent it2;
    p2.tl_color = TL_GREEN; p2.has_lanes = true;
    p2.lane_type[0] = LT_DASHED; p2.lane_type[1] = LT_DASHED;
    run(sm2, p2, it2, dt, 40);
    p2.ir_active = true;
    run(sm2, p2, it2, dt, 58);                    // 1.93s
    p2.ir_active = false;
    run(sm2, p2, it2, dt, 1);                     // 断 1 帧
    p2.ir_active = true;
    Output o2 = run(sm2, p2, it2, dt, 5);
    CHECK(o2.state == S_DRIVE, "IR: gap resets the 2s timer");

    // 变道中红外 3s -> 停车 (取消变道)
    StateMachine sm3; Percept p3; Intent it3;
    p3.tl_color = TL_GREEN; p3.has_lanes = true;
    p3.lane_type[0] = LT_DASHED; p3.lane_type[1] = LT_DASHED;
    it3.auto_lane_cmd = true;
    run(sm3, p3, it3, dt, 40);
    p3.laser_obs = true; p3.laser_evade = true;   // 0.30m -> 自动变道
    Output o3 = run(sm3, p3, it3, dt, 5);
    CHECK(o3.state == S_TURN_R, "IR: laser evade starts");
    p3.ir_active = true;
    o3 = run(sm3, p3, it3, dt, 96);
    CHECK(o3.state == S_STOP, "IR: during lane change -> stop");

    // 帧: S_STOP 发 10 (急停), 让 M0 取消在跑的变道并持续停
    {
        Output fo; fo.state = S_STOP; fo.ego_lane = 2;
        uint8_t fr[12];
        VehLink::buildFrame(1, fo, true, fr);
        CHECK(fr[5] == (uint8_t)S_FCW_BRAKE, "frame: S_STOP -> 10 (estop)");
        fo.state = S_DRIVE;
        VehLink::buildFrame(2, fo, true, fr);
        CHECK(fr[5] == (uint8_t)S_DRIVE, "frame: S_DRIVE -> 1");
    }
}

//==============================================================================
// 0x82 事件帧 + 变道保持/恢复/取消/超时
//==============================================================================
static void test_lane_event()
{
    printf("== test_lane_event (0x82 变道完成事件) ==\n");
    const float dt = 1.0f / 30.0f;

    struct Case { const char* name; uint8_t f[14]; int ev, dir, res, lane, dur; } cs[] = {
        {"0x82 L DONE 3->2",   {0xAA,0x55,0x01,0x82,0x08,0x01,0x01,0x00,0x02,0x00,0x68,0x10,0x00,0x49}, 1,1,0,2,4200},
        {"0x82 R CAPPED 1->2", {0xAA,0x55,0x02,0x82,0x08,0x01,0x02,0x01,0x02,0x00,0xD4,0x17,0x00,0x5C}, 1,2,1,2,6100},
        {"0x82 L CANCEL",      {0xAA,0x55,0x03,0x82,0x08,0x01,0x01,0x02,0x00,0x00,0x08,0x07,0x00,0x18}, 1,1,2,0,1800},
        {"0x82 JUNC L",        {0xAA,0x55,0x04,0x82,0x08,0x02,0x01,0x00,0x00,0x00,0xAC,0x0D,0x00,0x43}, 2,1,0,0,3500},
    };
    for (auto& c : cs) {
        VehLink::Event e;
        CHECK(VehLink::parseEvent(c.f, e), c.name);
        CHECK(e.event == c.ev && e.dir == c.dir && e.result == c.res &&
              e.lane_after == c.lane && e.dur_ms == c.dur, "0x82 fields");
    }
    {
        uint8_t f[14]; std::memcpy(f, cs[0].f, 14); f[13] ^= 0x5A; VehLink::Event e;
        CHECK(!VehLink::parseEvent(f, e), "0x82 bad CRC rejected");
        std::memcpy(f, cs[0].f, 14); f[3] = 0x81;
        CHECK(!VehLink::parseEvent(f, e), "0x82 wrong CMD rejected");
    }

    // 保持到 0x82 + DONE 更新车道
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        it.turn_req = 1;
        Output o = sm.tick(dt, p, it);
        it.turn_req = 0;
        o = run(sm, p, it, dt, 12);
        CHECK(o.state == S_TURN_L && o.ego_lane == 1, "lane: turn starts, lane flips");
        o = run(sm, p, it, dt, 90);           // 超过原 3s
        CHECK(o.state == S_TURN_L, "lane: held until 0x82 (>3s)");
        CHECK(o.turn_cmd == 1, "lane: turn light held");
        sm.on_lane_event(1, 0, 1);            // DONE, lane_after=1
        o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE && o.ego_lane == 1 && o.turn_cmd == 0,
              "lane: DONE -> DRIVE + lane_after + light off");
    }

    // CANCEL 回退到变道前车道
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        it.turn_req = 1;
        Output o = sm.tick(dt, p, it);
        it.turn_req = 0;
        o = run(sm, p, it, dt, 12);
        CHECK(o.ego_lane == 1, "lane: flipped before cancel");
        sm.on_lane_event(1, 2, 0);            // CANCEL
        o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE && o.ego_lane == 2, "lane: CANCEL -> revert to start");
    }

    // 12s 无 0x82 -> 超时结束
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        it.turn_req = 1;
        Output o = sm.tick(dt, p, it);
        it.turn_req = 0;
        o = run(sm, p, it, dt, 380);          // >12s
        CHECK(o.state == S_DRIVE, "lane: 12s no 0x82 -> timeout DRIVE");
    }

    // 变道中停车 -> 保持灯/等到 M0 续行完成事件
    {
        StateMachine sm; Percept p; Intent it;
        p.tl_color = TL_GREEN; p.has_lanes = true;
        p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;
        run(sm, p, it, dt, 40);
        it.turn_req = 1;
        Output o = sm.tick(dt, p, it);
        it.turn_req = 0;
        o = run(sm, p, it, dt, 12);
        const int lane_flipped = o.ego_lane;
        CHECK(lane_flipped == 1, "lane stop: flipped before stop");
        p.laser_obs = true; p.laser_evade = false;   // <=0.25 -> stop
        o = run(sm, p, it, dt, 20);
        CHECK(o.state == S_FCW_BRAKE || o.state == S_STOP, "lane stop: braking/stop");
        CHECK(o.turn_cmd == 1, "lane stop: turn light held");
        // 障碍移开 -> 主机发 1, M0 续行完成
        p.laser_obs = false; p.laser_evade = false; p.laser_clear = true;
        o = run(sm, p, it, dt, 90);
        CHECK(o.state == S_DRIVE, "lane stop: obstacle gone -> DRIVE (M0 resumes)");
        sm.on_lane_event(1, 0, lane_flipped);
        o = sm.tick(dt, p, it);
        CHECK(o.state == S_DRIVE && o.ego_lane == lane_flipped, "lane stop: 0x82 updates lane");
    }
}

int main()
{
    test_tracker();
    test_tracker_gap_dropout();
    test_tracker_stale_keep_rate();
    test_fcw_stop_resume();
    test_lane_band_resolve();
    test_lane_zone();
    test_classify_band();
    test_intrusion_gate();
    test_momentary_growth_hold();
    test_retreat_cancels_early();
    test_near_brake_no_alarm();
    test_side_shallow_no_trigger();
    test_side_deep_out_lane_no_trigger();
    test_collision_window();
    test_confirm_dropout_tolerant();
    test_collision_alarm_downgrade();
    test_no_residual_alarm();
    test_fcw_alarm_hold();
    test_parked_beside_no_hard();
    test_ttc_tier();
    test_close_hard_and_stop_silence();
    test_danger_stale_frame();
    test_tl_misdetect_not_stop();
    test_tl_real_red_stops();
    test_tl_misdetect_resume();
    test_tl_hold_red();
    test_tl_hold_green_no_false_stop();
    test_yellow_decel();
    test_select_tl();
    test_turn_boundary_block();
    test_solid_active_block();
    test_zebra_lane_dispatch();
    test_junction_light_flow();
    test_veh_uplink();
    test_laser_fallback();
    test_ir_stop_2s();
    test_lane_event();
    test_red_light_flow();
    test_red_light_run();
    test_red_creep();
    test_reset_key();
    test_danger_near_gate();
    test_danger_hold_dropout();
    test_solid_reject();
    test_dashed_turn();
    test_direct_lane_switch();
    test_lane_switch_at_red();
    test_junction_dispatch();
    test_auto_lane_change();
    test_obs_flicker_3d_evade();
    test_obs_stopped_evade_3d();
    test_ped_brake();
    test_danger_hysteresis();
    test_fcw();
    test_side_warn();
    test_side_warn_left();
    test_tl_filter();
    test_stop_gate();
    test_speed_latch();
    test_overspeed();
    test_overspeed_over_fcw();
    test_sprite_kind();
    test_stop_sign_slow();
    test_zebra_slow();
    test_obs_alarm();
    test_obs_admit_px();
    test_route_plan();
    test_boxes_same_object();
    test_tl_gate();
    test_accel_ui();
    test_red_green_resume();
    test_danger_mark();
    test_voice_obs_source_flag();


    printf("\n==============================\n");
    printf("PASS: %d   FAIL: %d\n", g_pass, g_fail);
    printf("==============================\n");
    return g_fail == 0 ? 0 : 1;
}

