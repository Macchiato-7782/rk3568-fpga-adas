/**
 * @file    line_follow_task2.h
 * @brief   TASK2 变道 — 向左转 → 直行 → 向右转回正 (行进中差速弧线)
 *
 * @note    文件名沿用工位/工程约定 (不删原文件), 模块内容已由
 *          "环形赛道循迹" 改为 "三阶段变道", 详见 .c 文件头说明.
 *
 * @details 阶段1 左转: 左轮慢/右轮快走左弧 → 阶段2 同速直行(斜向平移)
 *          → 阶段3 右弧回正(与阶段1镜像) → 阶段4 回正后继续直行
 *          → 自动减速停车. 参数集中在 line_follow_task2.c 顶部可调区.
 *          RPM 均为物理方向(正值=前进), 右轮符号约定同 lf_task4.
 */

#ifndef LINE_FOLLOW_TASK2_H
#define LINE_FOLLOW_TASK2_H

#include <stdint.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "task.h"

/** 启动一次 TASK2 变道流程 (菜单选中时调用, base 参数保留未用) */
void lf_task2_init(int32_t base_speed_rpm);

/** 20ms 周期步进: 按时序计算目标速度并经斜坡下发速度环 */
void lf_task2_step(void);

/** 三阶段+停车是否已全部完成 (app 层据此冻结计时/请求停车) */
bool lf_task2_is_done(void);

/** 当前阶段短名 (ASCII, 供 OLED 显示): Turn-Left/Straight/Turn-Right/Stopping/Done/Idle */
const char *lf_task2_phase_str(void);

/** 当前阶段号: 0=未启动/已完成, 1左转 2直行 3右转回正 4直行 5减速停车 (供灯光等判断) */
int lf_task2_get_phase(void);

/** 时间轴平移(暂停恢复用): 内部起点整体后移 delta, 暂停时长不计入时序 */
void lf_task2_shift_tick(TickType_t delta);

#endif /* LINE_FOLLOW_TASK2_H */
