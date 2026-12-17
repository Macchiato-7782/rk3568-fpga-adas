/**
 * @file    beep.h
 * @brief   蜂鸣器驱动 (PB7, 高电平触发)
 *
 * @note    有源蜂鸣器/带驱动模块: 高电平 = 发声.
 *          提供:
 *           - 上电自检短鸣一声 (BEEP_STARTUP_BEEP)
 *           - 报警模式 beep_alert(true/false): 间断鸣叫, 用于"到距离停车"等事件
 *           - 持续测试模式 BEEP_TEST_ENABLE (调试接线用)
 */

#ifndef BEEP_H
#define BEEP_H

#include <stdbool.h>
#include <stdint.h>

/** 急刹急促节奏半周期 ms (60 = 响60/灭60, ≈8.3Hz)
 *  @note 急刹时刹车灯闪烁使用**同一 tick 网格**采样该值, 因此声光同步 */
#define BEEP_URGENT_HALF_MS  60

/** 初始化: 配置 PB7 为输出并使蜂鸣器静音 (app_tasks_start 中调用) */
void beep_init(void);

/** 开/关 */
void beep_on(void);
void beep_off(void);

/** 翻转 */
void beep_toggle(void);

/** 响 ms 毫秒后自动关闭 (阻塞延时, 仅用于任务上下文) */
void beep_pulse_ms(uint32_t ms);

/** 报警模式: true=间断鸣叫(直到再传 false), false=停止 */
void beep_alert(bool enable);

/** 报警模式(带节奏档): urgent=true 用急促节奏(急刹/行人危险), false 用普通节奏 */
void beep_alert_ex(bool enable, bool urgent);

/** 报警是否处于激活状态 */
bool beep_is_alerting(void);

/** FreeRTOS 任务入口: 处理上电自检 / 报警鸣叫 / 测试鸣叫 */
void beep_task(void *pvParameters);

#endif /* BEEP_H */
