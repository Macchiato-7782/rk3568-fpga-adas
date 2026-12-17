/**
 * @file    line_follow_task2.c  TASK2 变道: 向左转 → 直行 → 向右转回正
 *
 * @brief  本文件按用户要求保留原名 (line_follow_task2), 内容已由
 *         "环形赛道循迹" 整体替换为 "四阶段变道" (原循迹代码已弃用):
 *           阶段1 左转:  左轮慢/右轮快, 走左弧
 *           阶段2 直行:  两轮同速, 斜向平移
 *           阶段3 右转回正: 与阶段1镜像 (右轮慢/左轮快)
 *           阶段4 直行:  回正后在新车道继续直行一段
 *         四个阶段跑完后按斜坡减速停车, 停稳后 lf_task2_is_done()=true,
 *         app_tasks 层据此冻结计时并请求停车 (另有 20s 超时兜底).
 *
 * ── 可调参数区 ──
 *   所有 #define 集中于此, 注释标注了调大/调小的效果.
 *
 *   ⚠ 各阶段 xxx_MS 已套上 APP_SPEED_MS(...): 会按 app_tasks.h 里的全局速度比例
 *     APP_SPEED_SCALE_PCT 自动拉长(降速补偿), 保证降速后"变道幅度"不变。
 *     要改的是括号里的"原速下时长", 例如 APP_SPEED_MS(1500)。
 */

#include "control/line_follow_task2.h"
#include "task/app_tasks.h"
#include "control/heading_hold.h"     /* 角度环: 变道后保持直行 */
#include "FreeRTOS.h"
#include "task.h"

/* ═══════════════════════════════════════════════════════════════
 *  阶段1: 向左转 (左弧, 左轮为内轮偏慢)
 * ═══════════════════════════════════════════════════════════════ */
#define TASK2_TURN1_MS       APP_SPEED_MS(1450)  /* 左转时长 ms  调大=车头偏转更多 调小=更少 */
#define TASK2_TURN1_LEFT_RPM  150    /* 阶段1 左轮(内) RPM  调大=弧更直 调小=转头更猛
                                      * ★差速 = 外250 − 内150 = 100 (2026-09-30 二次调大: 50→75→100) */
#define TASK2_TURN1_RIGHT_RPM 270    /* 阶段1 右轮(外) RPM  调大=弧更急/横移快 调小=更平缓 */

/* ═══════════════════════════════════════════════════════════════
 *  阶段2: 直行 (两轮同速, 斜向平移段)
 * ═══════════════════════════════════════════════════════════════ */
#define TASK2_STRAIGHT_MS    APP_SPEED_MS(600)   /* 直行时长 ms  调大=横向偏移更多 调小=更少 */
#define TASK2_STRAIGHT_LEFT_RPM  250 /* 直行速度 RPM        调大=更快 调小=更稳 */
#define TASK2_STRAIGHT_RIGHT_RPM 250 /* 两轮一致即走直 */

/* ═══════════════════════════════════════════════════════════════
 *  阶段3: 向右转回正 (右弧, 与阶段1镜像; 想对称回正就让左右速度与阶段1互换)
 * ═══════════════════════════════════════════════════════════════ */
#define TASK2_TURN2_MS       APP_SPEED_MS(1500)  /* 回正时长 ms  调大=回正过头(偏右) 调小=回正不足(仍偏左) */
#define TASK2_TURN2_LEFT_RPM  250    /* 阶段3 左轮(外) RPM  与阶段1右轮一致=对称 */
#define TASK2_TURN2_RIGHT_RPM 150    /* 阶段3 右轮(内) RPM  与阶段1左轮一致=对称 (差速 100) */

/* ═══════════════════════════════════════════════════════════════
 *  阶段4: 右转回正后继续直行 (完成变道后在新车道向前跑一段)
 * ═══════════════════════════════════════════════════════════════ */
#define TASK2_CRUISE_MS      APP_SPEED_MS(1000)  /* 回正后直行 ms  调大=跑得更远 调小=提前停 */
#define TASK2_CRUISE_LEFT_RPM  250   /* 阶段4 左轮 RPM      直行速度: 调大=更快 调小=更稳 */
#define TASK2_CRUISE_RIGHT_RPM 250   /* 阶段4 右轮 RPM      与左轮一致即走直 */

/* ═══════════════════════════════════════════════════════════════
 *  通用
 * ═══════════════════════════════════════════════════════════════ */
#define TASK2_RAMP_STEP      20      /* 目标斜坡 RPM/周期(20ms)  调大=加减速猛 调小=更平滑 */
#define TASK2_STOP_DEAD_RPM  15      /* 判定停稳阈值 RPM         调大=提前认定停稳 */

/* ── 收尾: 航向对准了才允许停车 (2026-10-10 用户要求) ──
 *   标称四阶段跑完后, 只要航向误差还没消失, 就继续留在"直行段"持续补正(角度环),
 *   不进入收尾停车; 对准判据见 heading_hold.h 的 YAW_HOLD_DONE_MDEG / _CONFIRM。 */
#define TASK2_NOMINAL_MS         (TASK2_TURN1_MS + TASK2_STRAIGHT_MS + \
                                  TASK2_TURN2_MS + TASK2_CRUISE_MS)
#define TASK2_YAW_ALIGN_WAIT_MS  2000   /* 最多多等多久 ms  调大=更执着  调小=更早收尾
                                         * (app_tasks 的 20s 超时仍兜底) */

/* ═══════════════════════════════════════════════════════════════
 *  内部状态
 * ═══════════════════════════════════════════════════════════════ */
static TickType_t g_start_tick;      /* 流程起点 tick (菜单启动时刻) */
static bool       g_started;
static bool       g_done;
static int32_t    g_cur_L, g_cur_R;  /* 当前已下发目标 (斜坡跟踪值) */
static int        g_last_phase;      /* 上一周期阶段号(用于阶段切换时给角度环换目标) */
static int        g_phase;           /* 当前阶段(含"航向对准等待"扩展后的结果) */
static bool       g_align_ok;        /* 航向已对准(或等待超时) → 允许收尾停车 */
static uint8_t    g_align_cnt;       /* 连续满足对准判据的次数 */

static int32_t lf2_ramp(int32_t cur, int32_t tgt)
{
    /* 减速(含停车)始终走斜坡, 避免急停甩尾 */
    if (cur > tgt) {
        cur -= TASK2_RAMP_STEP;
        if (cur < tgt) cur = tgt;
        return cur;
    }
#if APP_START_NO_RAMP
    return tgt;                 /* 提速: 直接把设定速度下发 (见 app_tasks.h) */
#else
    if (cur < tgt) {            /* 提速: 平滑加速 */
        cur += TASK2_RAMP_STEP;
        if (cur > tgt) cur = tgt;
    }
    return cur;
#endif
}

/* 由经过时间推断当前阶段 (仅内部/显示用)
 * 1=左转 2=斜向直行 3=右转回正 4=回正后直行 5=减速停车 */
static int lf2_phase_by_elapsed(int32_t elapsed_ms)
{
    if (elapsed_ms < TASK2_TURN1_MS) return 1;                 /* 左转 */
    elapsed_ms -= TASK2_TURN1_MS;
    if (elapsed_ms < TASK2_STRAIGHT_MS) return 2;              /* 斜向直行 */
    elapsed_ms -= TASK2_STRAIGHT_MS;
    if (elapsed_ms < TASK2_TURN2_MS) return 3;                 /* 右转回正 */
    elapsed_ms -= TASK2_TURN2_MS;
    if (elapsed_ms < TASK2_CRUISE_MS) return 4;                /* 回正后直行 */
    return 5;                                                  /* 减速停车 */
}

void lf_task2_init(int32_t base_speed_rpm)
{
    (void)base_speed_rpm;               /* 兼容旧调用, 参数保留未用 */
    g_started    = true;
    g_done       = false;
    g_cur_L      = 0;
    g_cur_R      = 0;
    g_last_phase = 0;
    g_phase      = 1;
    g_align_ok   = false;
    g_align_cnt  = 0;
    g_start_tick = xTaskGetTickCount();
    heading_hold_start();               /* 记下变道前的航向: 阶段3/4 要回到它 */
}

void lf_task2_step(void)
{
    if (!g_started || g_done) return;

    /* 外部请求停车(超时/按键退出): 斜坡回零 */
    if (app_tasks_is_stop_requested()) {
        g_cur_L = lf2_ramp(g_cur_L, 0);
        g_cur_R = lf2_ramp(g_cur_R, 0);
        app_tasks_set_wheel_speed_target(g_cur_L, -g_cur_R);
        if (g_cur_L == 0 && g_cur_R == 0) g_done = true;
        return;
    }

    int32_t elapsed_ms = (int32_t)(xTaskGetTickCount() - g_start_tick);
    int32_t tgt_L, tgt_R;
    int     phase = lf2_phase_by_elapsed(elapsed_ms);

    /* ── ★ 收尾判据: 回转/直行段持续补正, 航向没对准就不收尾 ──
     *   标称时间跑完(phase>=5)之后:
     *     已对准(连续 N 次)     → 允许进入收尾停车
     *     没对准且没等超上限     → 强制留在阶段4(巡航 + 角度环), 继续补正
     *     等超上限              → 放弃等待, 直接收尾(20s 总超时仍兜底) */
    if (phase >= 5 && !g_align_ok) {
        if (heading_hold_aligned()) {
            if (++g_align_cnt >= YAW_HOLD_DONE_CONFIRM) {
                g_align_ok = true;
            }
        } else {
            g_align_cnt = 0;
        }
        if (!g_align_ok) {
            if (elapsed_ms >= (TASK2_NOMINAL_MS + TASK2_YAW_ALIGN_WAIT_MS)) {
                g_align_ok = true;              /* 等够久了, 不再等 */
            } else {
                phase = 4;                      /* 继续直行补正 */
            }
        }
    }
    g_phase = phase;

    /* ── 阶段切换: 通知角度环换目标航向 (哪几段修正由 heading_hold.h 的阶段开关决定) ── */
    if (phase != g_last_phase) {
        heading_hold_on_phase_change(phase);
        g_last_phase = phase;
    }

    switch (phase) {
    case 1:                             /* 阶段1: 向左转, 左轮慢右轮快 */
        tgt_L = TASK2_TURN1_LEFT_RPM;
        tgt_R = TASK2_TURN1_RIGHT_RPM;
        break;
    case 2:                             /* 阶段2: 同速直行 */
        tgt_L = TASK2_STRAIGHT_LEFT_RPM;
        tgt_R = TASK2_STRAIGHT_RIGHT_RPM;
        break;
    case 3:                             /* 阶段3: 向右回正(开环差速按航向误差收油) */
    {
        /* ★ 治"摆过头": 离目标越近, 开环差速放得越小 ——
         *   误差 ≥ FF_FULL 保持原差速(回转速度不变), ≤ FF_ZERO 完全松开,
         *   只剩下角度环微调 → 到点即停, 不会冲过头再往回摆。 */
        int32_t s = heading_hold_ff_scale_permille();       /* 0 ~ 1000 */
        tgt_L = TASK2_STRAIGHT_LEFT_RPM +
                ((TASK2_TURN2_LEFT_RPM  - TASK2_STRAIGHT_LEFT_RPM)  * s) / 1000;
        tgt_R = TASK2_STRAIGHT_RIGHT_RPM +
                ((TASK2_TURN2_RIGHT_RPM - TASK2_STRAIGHT_RIGHT_RPM) * s) / 1000;
        break;
    }
    case 4:                             /* 阶段4: 回正后继续直行 */
        tgt_L = TASK2_CRUISE_LEFT_RPM;
        tgt_R = TASK2_CRUISE_RIGHT_RPM;
        break;
    case 5:                             /* 减速停车 */
    default:
        tgt_L = 0;
        tgt_R = 0;
        break;
    }

    /* ── 角度环修正(陀螺 yaw): 该阶段是否修正、目标航向是谁, 都由 heading_hold 决定 ──
     *   当前配置: 阶段3(回转) 与 阶段4(回正后直行) 修正; 阶段1/2 保持开环。
     *   corr > 0 = 需要左转 → 左轮减速 / 右轮加速 */
    {
        int32_t corr = heading_hold_correction_for_phase(phase);
        tgt_L -= corr;
        tgt_R += corr;
    }

    g_cur_L = lf2_ramp(g_cur_L, tgt_L);
    g_cur_R = lf2_ramp(g_cur_R, tgt_R);
    app_tasks_set_wheel_speed_target(g_cur_L, -g_cur_R);

    /* 停车斜坡走完且目标确为 0 → 变道完成 */
    if (tgt_L == 0 && tgt_R == 0 &&
        g_cur_L <= TASK2_STOP_DEAD_RPM && g_cur_R <= TASK2_STOP_DEAD_RPM) {
        g_done = true;
    }
}

bool lf_task2_is_done(void)
{
    return g_done;
}

/* 时间轴平移: 外部暂停(如激光距离保护)恢复后, 把内部起点整体后移,
 * 暂停时长不计入三阶段时序, 恢复后从暂停处接着执行. */
void lf_task2_shift_tick(TickType_t delta)
{
    g_start_tick += delta;
}

const char *lf_task2_phase_str(void)
{
    if (!g_started)                      return "Idle      ";
    if (g_done)                          return "Done      ";
    switch (g_phase) {
    case 1:                              return "Turn-Left ";
    case 2:                              return "Straight  ";
    case 3:                              return "Turn-Right";
    case 4:                              return "Cruise    ";
    case 5:
    default:                             return "Stopping  ";
    }
}

/* 当前阶段号 (供灯光/逻辑判断): 0=未启动/已完成, 1左转 2直行 3右转回正 4直行 5减速停车
 * ⚠ 含"航向对准等待"扩展: 标称时间到但还没对准时仍返回 4(巡航补正中) */
int lf_task2_get_phase(void)
{
    if (!g_started || g_done) return 0;
    return g_phase;
}
