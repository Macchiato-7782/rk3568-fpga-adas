/**
 * @file    line_follow_task5.c  TASK5 航向保持(角度环)测试动作
 *
 * @brief  起步 → 直行 → 变道 → 直行 → 停车, 用来验证陀螺角度环:
 *           1) 起步时左右轮不同速, 角度环能不能把车拉直
 *           2) 直行时能不能一直咬住"上电时的角度"
 *           3) 变道(复用 lf_task1/2)完成、航向对准后能不能继续走直
 *
 * ── 可调参数区 ──
 *   所有 #define 集中于此, 注释标注了调大/调小的效果.
 */

#include "control/line_follow_task5.h"
#include "control/heading_hold.h"
#include "control/line_follow_task1.h"
#include "control/line_follow_task2.h"
#include "task/app_tasks.h"
#include "UART/uart0.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

/* ═══════════════════════════════════════════════════════
 *  速度与时长
 * ═══════════════════════════════════════════════════════ */
#define TASK5_CRUISE_RPM       200     /* 直行巡航速度 RPM(两轮)   调大=更快 调小=更稳 */

/* 各阶段时长, 用 APP_SPEED_MS() 包一层 → 跟着全局速度比例自动补偿 */
#define TASK5_START_MS         APP_SPEED_MS(800)  /* 阶段1 起步时长(从 0 直接给到巡航) */
#define TASK5_STRAIGHT1_MS     APP_SPEED_MS(1000)  /* 阶段2 起步后直行时长 */
#define TASK5_STRAIGHT2_MS     APP_SPEED_MS(1000)  /* 阶段4 变道后直行时长 */
#define TASK5_LANE_MAX_MS      8000    /* 阶段3 变道最长等待 ms(兜底; 正常 5~7s) */

/* ═══════════════════════════════════════════════════════
 *  变道方向与停车
 * ═══════════════════════════════════════════════════════ */
#define TASK5_LANE_USE_RIGHT   1       /* 1=变道用 lf_task1(右变道)  0=用 lf_task2(左变道) */
#define TASK5_RAMP_STEP        20      /* 停车斜坡 RPM/周期(20ms)  调大=停得快 调小=更平滑 */
#define TASK5_STOP_DEAD_RPM    15      /* 判定停稳阈值 RPM         调大=提前认定停稳 */

/* ═══════════════════════════════════════════════════════
 *  内部状态 (静态全局)
 * ═══════════════════════════════════════════════════════ */
static int32_t    g_cur_L, g_cur_R;     /* 当前已下发目标(斜坡跟踪值) */
static int        g_phase;              /* 当前阶段 */
static bool       g_started, g_done;
static TickType_t g_start_tick;         /* 动作起点(计时/OLED 用) */
static TickType_t g_phase_tick;         /* 当前阶段起点 */
static int32_t    g_corr;               /* 最近一次角度环修正(调试) */
static bool       g_hold_on;            /* 本周期角度环是否在补正 */

/* 提速直通 + 减速斜坡(与 Task1/2 一致: 目标变大立即跟上, 变小走斜坡) */
static int32_t lf5_ramp(int32_t cur, int32_t tgt)
{
    if (cur < tgt) {
        return tgt;
    }
    cur -= TASK5_RAMP_STEP;
    return (cur < tgt) ? tgt : cur;
}

static void lf5_send(int32_t l, int32_t r)
{
    app_tasks_set_wheel_speed_target(l, -r);
}

void lf_task5_init(int32_t base_speed_rpm)
{
    char buf[96];

    (void)base_speed_rpm;               /* 兼容旧调用, 参数保留未用 */

    g_cur_L      = 0;
    g_cur_R      = 0;
    g_phase      = 1;
    g_started    = true;
    g_done       = false;
    g_corr       = 0;
    g_hold_on    = false;
    g_start_tick = xTaskGetTickCount();
    g_phase_tick = g_start_tick;

    /* ★ 记下"本动作开始时的航向"作为角度环目标(= 上电时的角度, 若上电后没转过) */
    heading_hold_start();

    snprintf(buf, sizeof(buf), "T5: 起步->直行->变道(%s)->直行 测试开始\r\n",
             TASK5_LANE_USE_RIGHT ? "右" : "左");
    uart0_sendStr(buf);
}

void lf_task5_step(void)
{
    int32_t    tgt_L, tgt_R;
    TickType_t now;

    if (!g_started || g_done) {
        return;
    }

    /* 外部请求停车(超时/按键/激光距离保护): 斜坡回零 */
    if (app_tasks_is_stop_requested()) {
        g_cur_L = lf5_ramp(g_cur_L, 0);
        g_cur_R = lf5_ramp(g_cur_R, 0);
        lf5_send(g_cur_L, g_cur_R);
        if (g_cur_L == 0 && g_cur_R == 0) {
            g_done = true;
        }
        return;
    }

    now = xTaskGetTickCount();

    /* ── 阶段3(变道): 交给 lf_task1/2 跑完(自带角度环), 航向对准后立刻接管 ── */
    if (g_phase == 3) {
        bool fin;
#if TASK5_LANE_USE_RIGHT
        lf_task1_step();
        fin = (lf_task1_get_phase() >= 5) || lf_task1_is_done();
#else
        lf_task2_step();
        fin = (lf_task2_get_phase() >= 5) || lf_task2_is_done();
#endif
        if (!fin && (int32_t)(now - g_phase_tick) < TASK5_LANE_MAX_MS) {
            return;                     /* 本周期速度由变道模块下发 */
        }
        /* 变道完成(或等超时) → 进入阶段4, 本周期就接管速度, 不停车 */
        g_phase      = 4;
        g_phase_tick = now;
    }

    /* ── 阶段推进(1/2/4 按时间; 5 由斜坡走完判定) ── */
    switch (g_phase) {
    case 1:                             /* 起步 */
        if ((int32_t)(now - g_phase_tick) >= TASK5_START_MS) {
            g_phase = 2;
            g_phase_tick = now;
        }
        break;
    case 2:                             /* 起步后直行 */
        if ((int32_t)(now - g_phase_tick) >= TASK5_STRAIGHT1_MS) {
            g_phase      = 3;
            g_phase_tick = now;
#if TASK5_LANE_USE_RIGHT
            lf_task1_init(0);           /* 右变道 */
#else
            lf_task2_init(0);           /* 左变道 */
#endif
            return;                     /* 下一周期开始跑变道动作 */
        }
        break;
    case 4:                             /* 变道后直行 */
        if ((int32_t)(now - g_phase_tick) >= TASK5_STRAIGHT2_MS) {
            g_phase = 5;
            g_phase_tick = now;
        }
        break;
    default:                            /* 阶段5: 停车 */
        break;
    }

    /* ── 目标速度 ── */
    if (g_phase == 5) {
        tgt_L = 0;
        tgt_R = 0;
    } else {
        tgt_L = TASK5_CRUISE_RPM;
        tgt_R = TASK5_CRUISE_RPM;

        /* ★ 角度环(起步/直行段): 目标 = 本动作开始时的航向(≈上电角度)
         *   起步时左右轮不同速 → 这里立刻补差速把车拉直, 不再"越走越斜"。
         *   用 P+I 长时保持(见 heading_hold.h): I 负责把恒定的轮速差学掉。 */
        heading_hold_hold_ref();
        {
            int32_t corr = heading_hold_steady_correction((tgt_L + tgt_R) / 2);
            g_corr    = corr;
            g_hold_on = (corr != 0);
            tgt_L -= corr;              /* corr > 0 = 需要左转 */
            tgt_R += corr;
        }
    }

    g_cur_L = lf5_ramp(g_cur_L, tgt_L);
    g_cur_R = lf5_ramp(g_cur_R, tgt_R);
    lf5_send(g_cur_L, g_cur_R);

    /* 停车斜坡走完 → 动作完成 */
    if (g_phase == 5 &&
        g_cur_L <= TASK5_STOP_DEAD_RPM && g_cur_R <= TASK5_STOP_DEAD_RPM) {
        g_done = true;
        uart0_sendStr("T5: 测试完成\r\n");
    }
}

/* ── 查询接口 ── */

int lf_task5_get_phase(void)
{
    if (!g_started || g_done) {
        return 0;
    }
    return g_phase;
}

const char *lf_task5_phase_str(void)
{
    if (!g_started)                      return "Idle      ";
    if (g_done)                          return "Done      ";
    switch (g_phase) {
    case 1:                              return "Start     ";
    case 2:                              return "Straight1 ";
    case 3:                              return "Lane-Chg  ";
    case 4:                              return "Straight2 ";
    case 5:
    default:                             return "Stopping  ";
    }
}

int32_t lf_task5_get_error(void)
{
    /* 航向误差, 0.1° 为单位(正 = 需要左转) */
    return (int32_t)(heading_hold_error_deg() * 10.0f);
}

bool lf_task5_line_detected(void)
{
    return g_hold_on;                   /* 角度环本周期是否在补正 */
}

bool lf_task5_is_done(void)
{
    return g_done;
}

TickType_t lf_task5_get_timer_tick(void)
{
    if (!g_started) {
        return 0;
    }
    return g_start_tick;                /* 动作开始即计时 */
}

void lf_task5_shift_tick(TickType_t delta)
{
    g_start_tick += delta;
    g_phase_tick += delta;
}
