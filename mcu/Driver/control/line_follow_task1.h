/**
 * @file    line_follow_task1.h
 * @brief   TASK1 变道 — 向右转 → 直行 → 向左转回正 (TASK2 的镜像: 右变道)
 *
 * @details 与 TASK2(左变道) 完全对称, 阶段参数反向:
 *          阶段1 右转: 右轮慢/左轮快走右弧 → 阶段2 同速直行(斜向平移)
 *          → 阶段3 左弧回正 → 阶段4 回正后继续直行 → 自动减速停车.
 *          参数集中在 line_follow_task1.c 顶部可调区.
 *          RPM 均为物理方向(正值=前进), 右轮符号约定同 lf_task4.
 */

#ifndef LINE_FOLLOW_TASK1_H
#define LINE_FOLLOW_TASK1_H

#include <stdint.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

/** 启动一次 TASK1 右变道流程 (菜单选中时调用, base 参数保留未用) */
void lf_task1_init(int32_t base_speed_rpm);

/** 20ms 周期步进: 按时序计算目标速度并经斜坡下发速度环 */
void lf_task1_step(void);

/** 四个阶段+停车是否已全部完成 */
bool lf_task1_is_done(void);

/** 当前阶段短名 (ASCII, 供 OLED 显示) */
const char *lf_task1_phase_str(void);

/** 当前阶段号: 0=未启动/已完成, 1右转 2直行 3左转回正 4直行 5减速停车 (供灯光等判断) */
int lf_task1_get_phase(void);

/** 时间轴平移(暂停恢复用): 内部起点整体后移 delta */
void lf_task1_shift_tick(TickType_t delta);

#endif /* LINE_FOLLOW_TASK1_H */
