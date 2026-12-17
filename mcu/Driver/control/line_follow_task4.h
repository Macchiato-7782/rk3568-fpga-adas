/**
 * @file    line_follow_task4.h
 * @brief   TASK4 直线运动 — 全程匀加速→停止
 *
 * @details A点出发, 全程匀加速直线运动, 加速度轻柔保证钢球稳定 (±1cm).
 *          车速达到起步阈值后 OLED 才开始计时, 运动结束计时冻结.
 */

#ifndef LINE_FOLLOW_TASK4_H
#define LINE_FOLLOW_TASK4_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

/** 初始化 TASK4 运动状态 */
void lf_task4_init(void);

/** 直线运动: 全程匀加速→停止, 左右轮同速 */
void lf_task4_step(void);

/** 运动是否已结束 */
bool lf_task4_is_done(void);

/** 是否处于减速段 (供刹车灯等判断) */
bool lf_task4_is_deceleration(void);

/** 获取计时起点 tick, 0=计时尚未开始 (速度未达起步阈值) */
TickType_t lf_task4_get_timer_tick(void);

/** 时间轴平移(暂停恢复用): 起点/计时起点整体后移 delta */
void lf_task4_shift_tick(TickType_t delta);

#endif
