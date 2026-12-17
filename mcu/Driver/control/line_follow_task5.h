/**
 * @file    line_follow_task5.h
 * @brief   TASK5 —— 航向保持(角度环)测试动作: 起步 → 直行 → 变道 → 直行
 *
 * @note    2026-10-10 改造: 原来的「8 路灰度环形循迹」已无用(灰度传感器未接线),
 *          改为验证陀螺角度环的测试流程:
 *            阶段1 起步   从 0 直接给到巡航速度(不走加速斜坡) —— 观察起步是否跑偏
 *            阶段2 直行   等速直行, 角度环咬住"本动作开始时的航向"
 *            阶段3 变道   复用 lf_task1(右变道) / lf_task2(左变道), 自带角度环,
 *                         并在航向对准后立刻接管继续直行(**不**走变道模块的停车段)
 *            阶段4 直行   变道后继续直行, 回到同一航向
 *            阶段5 停车   斜坡回零
 *          角度环: 起步/直行段用 P+I 长时保持(目标 = 动作开始时的航向 ≈ 上电角度),
 *                  变道段由 lf_task1/2 的阶段逻辑接管 —— 见 heading_hold.h。
 *          ⚠ 文件名是历史遗留(line_follow_task5), 未改名以保持 app_tasks 接口不变。
 */

#ifndef LINE_FOLLOW_TASK5_H
#define LINE_FOLLOW_TASK5_H

#include <stdint.h>
#include <stdbool.h>
#include "FreeRTOS.h"
#include "task.h"

/** 初始化 TASK5 测试动作(参数为兼容旧调用保留, 未使用);
 *  会记下当前航向作为角度环目标(= 上电时的角度) */
void lf_task5_init(int32_t base_speed_rpm);

/** 每次循环调用(20ms): 推进阶段、下发速度、跑角度环 */
void lf_task5_step(void);

/** 阶段号: 0=未启动/已完成, 1起步 2直行 3变道 4直行 5停车 */
int lf_task5_get_phase(void);

/** 阶段名(OLED 显示用) */
const char *lf_task5_phase_str(void);

/** 当前航向误差(0.1° 单位, 正 = 需要左转), 供显示/调试 */
int32_t lf_task5_get_error(void);

/** 角度环本周期是否在补正(有修正量输出) */
bool lf_task5_line_detected(void);

/** 动作是否已完成(停车斜坡走完) */
bool lf_task5_is_done(void);

/** 获取计时起点 tick(动作开始即计时), 0=尚未开始 —— 供 OLED 计时与 30s 兜底 */
TickType_t lf_task5_get_timer_tick(void);

/** 时间轴平移(暂停恢复用): 起点/阶段起点整体后移 delta */
void lf_task5_shift_tick(TickType_t delta);

#endif
