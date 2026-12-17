/**
 * @file    speed_service.c
 * @brief   速度环适配层实现：FreeRTOS 队列 + 编码器读取 + TB6612 输出。
 */

#include "service/speed_service.h"
#include "control/speed_loop_core.h"
#include "encoder/encoder.h"
#include "tb6612/tb6612.h"
#include "FreeRTOS.h"
#include "queue.h"
#include <stddef.h>

/* ═══════════════════════════════════════════════════════════════
 *  起步助推 总开关   (2026-09-30 重做: 原"低速启动前馈")
 *
 *  1 = 启用(推荐): **每轮独立**判定 —— 该轮实测转速还没到
 *      START_KICK_RELEASE_RPM 时, 把这一侧 PWM 抬到至少 START_KICK_PWM;
 *      转速一到就按 START_KICK_DECAY 逐窗口衰减到 0(软着陆), 本次结束,
 *      目标归零后才重新武装。
 *      ⇒ 静摩擦大的一侧被多推一会儿 → 两轮起步更同步;
 *      ⇒ 衰减而不是硬切, 避免撤助推瞬间掉速又一顿;
 *      ⇒ 且不会像旧版那样在低速段反复通断。
 *  0 = 关闭: 只靠增量式 PID 累积 PWM(Ki=0.01, 约 1~2s 才到 30 左右),
 *      起步会因两轮静摩擦不同而歪一点。
 *  强度/结束转速/超时都在 speed_loop_core.c 顶部的 START_KICK_* 调。
 *
 *  为什么重做: 旧版按"设定点误差 >2RPM"门控(两轮等量前馈), 低速段会反复
 *  通断 → 实测"一顿一顿"; 新版改为按**实测转速**门控 + 一次性闩锁。 */
#define SPEED_SERVICE_START_KICK_ENABLE  1

/** 速度目标消息 */
typedef struct {
    int32_t left_rpm;
    int32_t right_rpm;
    bool start_kick_enable;
} speed_target_msg_t;

static QueueHandle_t g_speed_target_queue = NULL;
static QueueHandle_t g_speed_state_queue = NULL;
static speed_loop_core_t g_speed_core;
static bool g_start_kick_enable = false;

static void speed_service_publish_snapshot(void)
{
    speed_loop_core_output_t output = {0};
    speed_loop_core_get_output(&g_speed_core, &output);
    speed_service_state_t state = {0};
    state.left_rpm = output.left_rpm;
    state.right_rpm = output.right_rpm;
    state.left_target_rpm = output.left_target_rpm;
    state.right_target_rpm = output.right_target_rpm;
    state.stopped = output.stopped;
    (void)xQueueOverwrite(g_speed_state_queue, &state);
}

bool speed_service_init(void)
{
    if (g_speed_target_queue == NULL)
        g_speed_target_queue = xQueueCreate(1, sizeof(speed_target_msg_t));
    if (g_speed_state_queue == NULL)
        g_speed_state_queue = xQueueCreate(1, sizeof(speed_service_state_t));
    if (g_speed_target_queue == NULL || g_speed_state_queue == NULL)
        return false;
    g_start_kick_enable = SPEED_SERVICE_START_KICK_ENABLE;
    speed_loop_core_init(&g_speed_core);
    encoder_reset();
    speed_service_publish_snapshot();
    return true;
}

bool speed_service_set_target_with_ff(int32_t left_rpm, int32_t right_rpm,
                                      bool start_kick_enable)
{
    if (g_speed_target_queue == NULL) return false;
    speed_target_msg_t target = { left_rpm, right_rpm, start_kick_enable };
    return (xQueueOverwrite(g_speed_target_queue, &target) == pdPASS);
}

bool speed_service_set_target(int32_t left_rpm, int32_t right_rpm)
{
    return speed_service_set_target_with_ff(left_rpm, right_rpm,
                                            SPEED_SERVICE_START_KICK_ENABLE);
}

void speed_service_step_10ms(void)
{
    speed_target_msg_t new_target;
    if (g_speed_target_queue != NULL &&
        xQueueReceive(g_speed_target_queue, &new_target, 0) == pdPASS) {
        g_start_kick_enable = new_target.start_kick_enable;
        if (speed_loop_core_set_target(&g_speed_core,
                                       new_target.left_rpm,
                                       new_target.right_rpm)) {
            tb6612_brake();
            speed_service_publish_snapshot();
        }
    }

    encoder_data_t encoder;
    encoder_get_data(&encoder);

    speed_loop_core_output_t output = {0};
    if (speed_loop_core_update(&g_speed_core,
                               encoder.left_delta,
                               encoder.right_delta,
                               SPEED_LOOP_CORE_SAMPLE_PERIOD_MS,
                               ENCODER_COUNTS_PER_REV,
                               g_start_kick_enable,
                               &output)) {
        if (output.brake) {
            tb6612_brake();
        } else {
            tb6612_set_speed((int16_t)output.left_pwm,
                             (int16_t)output.right_pwm);
        }
    }

    speed_service_publish_snapshot();
}

bool speed_service_get_state(speed_service_state_t *out)
{
    if (g_speed_state_queue == NULL || out == NULL ||
        xQueuePeek(g_speed_state_queue, out, 0) != pdPASS)
        return false;
    return true;
}

bool speed_service_wheels_stopped_snapshot(void)
{
    speed_service_state_t state = {0};
    if (!speed_service_get_state(&state)) return false;
    return state.stopped;
}

void speed_service_set_pid(int32_t kp_milli, int32_t ki_milli, int32_t kd_milli)
{
    pid_inc_set_gain(&g_speed_core.left_pid,  kp_milli, ki_milli, kd_milli);
    pid_inc_set_gain(&g_speed_core.right_pid, kp_milli, ki_milli, kd_milli);
}
