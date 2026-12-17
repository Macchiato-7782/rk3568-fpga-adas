/**
 * @file    line_follow_task4.c  TASK4 直线运动
 *
 * @brief  三阶段速度曲线: 加速段 → 巡航段 → 减速段.
 *         车速达到起步阈值后开始计时.
 *         加速时长/减速时长/加速度/减速度 均可通过 #define 独立调整.
 *
 * ── 可调参数区 ──
 */

#include "control/line_follow_task4.h"
#include "task/app_tasks.h"
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"

/* ═══════════════════════════════════════════════════════════════
 *  时间参数
 * ═══════════════════════════════════════════════════════════════ */
#define TASK4_ACCEL_TIME_S          3.5       /* 加速时长 (秒)                    调大=加速更久 调小=更快达Vmax */
#define TASK4_DECEL_TIME_S          4.5      /* 减速时长 (秒)                    调大=减速更平缓 调小=减速更快 */
#define TASK4_TOTAL_TIME_S          8        /* 总计时时长 (秒)                  调大=跑更久 调小=跑更短 */
                                             /* 巡航时长 = TOTAL - ACCEL - DECEL */

/* ═══════════════════════════════════════════════════════════════
 *  速度参数
 * ═══════════════════════════════════════════════════════════════ */
#define TASK4_ACCEL_RPM_PER_S       70     /* 加速度 RPM/s                     调大=加速猛 调小=加速柔和 */
#define TASK4_DECEL_RPM_PER_S       60
/* 减速度 RPM/s                     调大=减速猛 调小=减速柔和 */
#define TASK4_VMAX_RPM              300    /* 最大巡航速度 RPM                 调大=极速快 调小=更省电 */
#define TASK4_START_THRESHOLD_RPM   60    /* 起步阈值 RPM, 超此值才开始计时   调大=不计时区间更长 */

/* ═══════════════════════════════════════════════════════════════
 *  内部状态
 * ═══════════════════════════════════════════════════════════════ */
static TickType_t g_start_tick;      /* 速度计算起点 (按下按钮) */
static bool      g_started;
static bool      g_timing_started;   /* 计时是否已开始 */
static TickType_t g_timer_tick;      /* 计时起点 (车速达阈值) */

void lf_task4_init(void)
{
    g_start_tick = 0;
    g_started    = false;
    g_timing_started = false;
    g_timer_tick = 0;
}

void lf_task4_step(void)
{
    if (!g_started) {
        g_start_tick = xTaskGetTickCount();
        g_started    = true;
    }

    int32_t target_rpm;

    if (!g_timing_started) {
        /* 起步阶段: 加速到阈值, 不计时 */
        int32_t elapsed_ms = (int32_t)(xTaskGetTickCount() - g_start_tick);
        target_rpm = (TASK4_ACCEL_RPM_PER_S * elapsed_ms) / 1000;
        if (target_rpm >= TASK4_START_THRESHOLD_RPM) {
            g_timing_started = true;
            g_timer_tick = xTaskGetTickCount();
        }
    } else {
        /* 计时阶段: 加速 → 巡航 → 减速 */
        int32_t elapsed_ms = (int32_t)(xTaskGetTickCount() - g_timer_tick);
        int32_t elapsed_s  = elapsed_ms / 1000;

        if (elapsed_s < TASK4_ACCEL_TIME_S) {
            /* 加速段: 从阈值线性加速到 Vmax */
            target_rpm = TASK4_START_THRESHOLD_RPM +
                         (TASK4_ACCEL_RPM_PER_S * elapsed_ms) / 1000;
            if (target_rpm > TASK4_VMAX_RPM) target_rpm = TASK4_VMAX_RPM;
        } else if (elapsed_s < TASK4_TOTAL_TIME_S - TASK4_DECEL_TIME_S) {
            /* 巡航段: 恒定 Vmax */
            target_rpm = TASK4_VMAX_RPM;
        } else if (elapsed_ms < TASK4_TOTAL_TIME_S * 1000) {
            /* 减速段: 从 Vmax 线性减速到 0 */
            int32_t decel_start_ms = (TASK4_TOTAL_TIME_S - TASK4_DECEL_TIME_S) * 1000;
            int32_t decel_elapsed = elapsed_ms - decel_start_ms;
            target_rpm = TASK4_VMAX_RPM - (TASK4_DECEL_RPM_PER_S * decel_elapsed) / 1000;
            if (target_rpm < 0) target_rpm = 0;
        } else {
            target_rpm = 0;
        }
    }

    app_tasks_set_wheel_speed_target(target_rpm, -target_rpm);
}

bool lf_task4_is_done(void)
{
    if (!g_started || !g_timing_started) return false;
    return (int32_t)(xTaskGetTickCount() - g_timer_tick) >= TASK4_TOTAL_TIME_S * 1000;
}

/* 是否处于减速段 (供刹车灯判断): 计时开始后, 进入"总时长-减速时长"即减速 */
bool lf_task4_is_deceleration(void)
{
    if (!g_started || !g_timing_started) return false;
    int32_t elapsed_ms = (int32_t)(xTaskGetTickCount() - g_timer_tick);
    int32_t decel_start = (int32_t)((TASK4_TOTAL_TIME_S - TASK4_DECEL_TIME_S) * 1000);
    return (elapsed_ms >= decel_start &&
            elapsed_ms < (int32_t)(TASK4_TOTAL_TIME_S * 1000));
}

TickType_t lf_task4_get_timer_tick(void)
{
    if (!g_timing_started) return 0;
    return g_timer_tick;
}

/* 时间轴平移(暂停恢复用): 起点与计时起点整体后移, 暂停时长不计入速度曲线 */
void lf_task4_shift_tick(TickType_t delta)
{
    if (g_started)        g_start_tick += delta;
    if (g_timing_started) g_timer_tick += delta;
}
