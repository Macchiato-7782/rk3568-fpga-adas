//==============================================================================
// diag_accel.cpp : 诊断加速/巡航/限速下 accel 输出抖动 (UI "加速中/正常行驶" 乱跳)
//   g++ -std=c++17 -O2 diag_accel.cpp adas_state.cpp -o diag_accel -lm
//==============================================================================
#include "adas_state.h"
#include <cstdio>

using namespace adas;

int main()
{
    Percept p; p.tl_color = TL_GREEN; p.has_lanes = true;
    p.lane_type[0] = LT_DASHED; p.lane_type[1] = LT_DASHED;

    {
        printf("=== A: 起步到巡航 (无操作) ===\n");
        StateMachine sm; Intent it;
        int flips = 0; bool prev = false;
        for (int i = 0; i < 240; ++i) {
            Output o = sm.tick(1.0f / 30.0f, p, it);
            bool acc = (o.state == S_DRIVE && o.accel > 8.0f);
            if (i > 0 && acc != prev) flips++;
            prev = acc;
            if (i % 5 == 0 || (i >= 45 && i <= 70))
                printf("i=%3d v=%7.3f accel=%8.3f %s %s\n", i, o.speed, o.accel,
                       state_name(o.state), acc ? "<ACCEL>" : "");
        }
        printf("A 状态文字翻转次数: %d\n\n", flips);
    }

    {
        printf("=== B: 巡航中按住 Shift 加速 (60~120帧) ===\n");
        StateMachine sm; Intent it;
        int flips = 0; bool prev = false;
        for (int i = 0; i < 200; ++i) {
            it.accel_cmd = (i >= 60 && i < 120);
            Output o = sm.tick(1.0f / 30.0f, p, it);
            bool acc = (o.state == S_DRIVE && o.accel > 8.0f);
            if (i > 0 && acc != prev) flips++;
            prev = acc;
            if (i % 10 == 0) printf("i=%3d v=%7.3f accel=%8.3f %s\n", i, o.speed, o.accel, acc ? "<ACCEL>" : "");
        }
        printf("B 状态文字翻转次数: %d\n\n", flips);
    }

    {
        printf("=== C: 限速40 (目标37; 100帧后出现) ===\n");
        StateMachine sm; Intent it;
        int flips = 0; bool prev = false;
        for (int i = 0; i < 300; ++i) {
            p.speed_limit = (i > 100) ? 40 : 0;
            Output o = sm.tick(1.0f / 30.0f, p, it);
            bool acc = (o.state == S_DRIVE && o.accel > 8.0f);
            if (i > 0 && acc != prev) flips++;
            prev = acc;
            if (i % 10 == 0) printf("i=%3d v=%7.3f accel=%8.3f %s\n", i, o.speed, o.accel, acc ? "<ACCEL>" : "");
        }
        printf("C 状态文字翻转次数: %d\n\n", flips);
    }

    {
        printf("=== D: 巡航中 ↑ 脉冲 (60~68帧) ===\n");
        StateMachine sm; Intent it;
        int flips = 0; bool prev = false;
        for (int i = 0; i < 150; ++i) {
            it.go_cmd = (i >= 60 && i < 68);
            Output o = sm.tick(1.0f / 30.0f, p, it);
            bool acc = (o.state == S_DRIVE && o.accel > 8.0f);
            if (i > 0 && acc != prev) flips++;
            prev = acc;
            if (i % 3 == 0) printf("i=%3d v=%7.3f accel=%8.3f %s\n", i, o.speed, o.accel, acc ? "<ACCEL>" : "");
        }
        printf("D 状态文字翻转次数: %d\n\n", flips);
    }
    return 0;
}
