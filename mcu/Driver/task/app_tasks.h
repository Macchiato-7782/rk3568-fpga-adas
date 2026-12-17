/**
 * @file    app_tasks.h
 * @brief   speed-only 应用层 FreeRTOS 任务与对外控制/状态接口
 */
#ifndef APP_TASKS_H
#define APP_TASKS_H

#include <stdbool.h>
#include <stdint.h>

/* ═══════════════════════════════════════════════════════════════
 *  ★ 全局行驶速度比例 (2026-09-30 新增) —— 想整体调快/调慢就改这里
 *
 *  作用范围: Task1/2/4/5 的行驶速度 **和** ADAS 接管后的行驶速度。
 *            全工程所有目标速度都经过 app_tasks_set_wheel_speed_target(),
 *            在这一处统一缩放, 所以改一个数字两边同时生效。
 *  取值: **100 = 原速（当前值：不缩放，且 `app_speed_scale()` 走零开销分支）**；
 *        85 / 70 / 50 / 30 = 分别降到该比例   **调大=更快, 调小=更慢**
 *  范围: 1~200 (禁止填 0, 会导致编译期除零)
 *  不影响的量: PID 参数、编码器标定、停稳判定、起步阈值(这些用的是反馈值);
 *              各任务内部"外轮/内轮""巡航/转向"的速度比例关系也保持不变。
 *
 *  ⚠ Task1/2 (以及 ADAS 复用的变道) 是"按时间分阶段"的: 降速后每阶段行进
 *    距离会同比变短 → 变道横向幅度变小。用下面的补偿开关抵消这一点。
 *  ⚠ 调小比例时无需再改前馈上限: `SPEED_START_FF_SETPOINT_RPM` 已设为 **300**
 *    (=100% 时的最大速度), 覆盖 1~100% 全部比例。
 * ═══════════════════════════════════════════════════════════════ */
#define APP_SPEED_SCALE_PCT        100

/* Task1/2 阶段时长自动补偿:
 *   1 = 开启(推荐): 阶段时长按 100/比例 拉长 (100% 时即原值 1500ms; 85% 时 1500→1764ms),
 *       变道距离/横向幅度与降速前一致, 只是整体动作变慢;
 *   0 = 关闭: 阶段时长不动, 降速后变道幅度同比变小。
 * 说明: ADAS 变道复用 Task1/2, 所以本开关同样作用于 ADAS 变道。
 * ⚠ 比例不要低于 25%: 补偿后四个阶段总时长 = 4800×100/比例 ms,
 *   低于 25% 就会超过 Task1/2 的 20s 超时兜底而被中途截断
 *   (100% 时 4.8s、85% 时 5.6s、70% 时 6.9s、50% 时 9.6s、30% 时 16.0s)。 */
#define APP_SPEED_TIME_COMPENSATE  1

/* 给 line_follow_task1/2.c 用: 把"原速下的阶段时长 ms"套上补偿。
 * 括号里请写整数字面量(如 1500), 保持"想调就改这个数字"的手感。 */
#if APP_SPEED_TIME_COMPENSATE
#define APP_SPEED_MS(v)            ((v) * 100 / APP_SPEED_SCALE_PCT)
#else
#define APP_SPEED_MS(v)            (v)
#endif

/* ★ 起步跳过加速斜坡 (2026-09-30 新增)
 *   1 = 提速时**直接把设定速度下发**(不走斜坡): 两轮在同一时刻拿到同一个目标,
 *       避免低速起步时"谁先挣脱静摩擦谁先走"导致的车身偏移;
 *   0 = 保留原有加速斜坡(起步更柔和, 但存在上述两轮不同步问题)。
 * 注意: 只跳过**加速**阶段。减速/停车仍按原斜坡(20RPM/20ms), 避免急停甩尾;
 *       ADAS 的 "state 2 斜坡减速停" 同样保持原样。
 * 相关: 起步真正的主力是低速启动前馈 —— 见 speed_service.c 的
 *       SPEED_SERVICE_LOW_SPEED_FF_ENABLE, 强度在 speed_loop_core.c 的 SPEED_START_FF_PWM。 */
#define APP_START_NO_RAMP          1

/** @brief 应用程序模式状态机 */
typedef enum {
    APP_MODE_IDLE  = 0,  /**< 上电菜单: 四行选择 Task1/Task2/Task4/Task5 */
    APP_MODE_TASK1,       /**< 题目一: 右变道(右转→直行→左转回正), OLED "Task1" + 计时 + 阶段 */
    APP_MODE_TASK2,       /**< 题目二: 左变道(左转→直行→右转回正), OLED "Task2" + 计时 + 阶段 */
    APP_MODE_TASK4,       /**< 题目四: 直线运动, OLED 显示 "Task4" + 计时 */
    APP_MODE_TASK5,       /**< 题目五: 预留空任务, OLED 显示 "Task5" */
    APP_MODE_ADAS         /**< ADAS 接管: 由上位机决策帧驱动运动(智驾使能后自动进入) */
} app_mode_t;

/** @brief 对外两轮速度快照；不包含 PWM/PID 等内部状态。 */
typedef struct {
    int32_t left_rpm;
    int32_t right_rpm;
    int32_t left_target_rpm;
    int32_t right_target_rpm;
    bool stopped;
} app_wheel_speed_t;


bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm);
bool app_tasks_get_wheel_speed(app_wheel_speed_t *out);

/** @brief 请求全局停车：所有速度写入任务随后都将目标清零 */
void app_tasks_request_stop(void);

/** @brief 查询是否已请求全局停车 */
bool app_tasks_is_stop_requested(void);

/** @brief 清除全局停车标志（允许电机重新运转） */
void app_tasks_clear_stop_requested(void);

/** @brief 获取当前应用程序模式 */
app_mode_t app_tasks_get_mode(void);

/** @brief 设置当前应用程序模式 */
void app_tasks_set_mode(app_mode_t mode);

void app_tasks_start(void);

#endif /* APP_TASKS_H */
