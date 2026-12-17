/**
 * @file    speed_loop_core.c
 * @brief   速度环纯算法核心实现：滤波、斜坡、PID、低速前馈、PWM 计算。
 *
 * @details 不依赖 FreeRTOS/编码器驱动/TB6612，仅做纯运算。硬件适配由
 *          speed_service 负责。节拍：10ms 采样，5 次累计一个 50ms 窗口做 PID。
 *          单位约定：RPM 为整数，内部滤波用 RPM×10 保留精度；PWM 为整数。
 */
#include "control/speed_loop_core.h"
#include "common/util.h"
#include <stddef.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  速度环可调参数区
 * ═══════════════════════════════════════════════════════════════════════════ */
#define PID_DEFAULT_KP_MILLI             60    /* Kp = 0.060 */
#define PID_DEFAULT_KI_MILLI             10    /* Ki = 0.010, 减积分累积超调 */
#define PID_DEFAULT_KD_MILLI             0     /* Kd = 0，避免放大量化噪声 */
#define PID_OUTPUT_MIN                   (-80) /* PWM 输出下限 */
#define PID_OUTPUT_MAX                   (80)  /* PWM 输出上限 */
#define SPEED_RAMP_STEP_RPM              200   /* 每周期斜坡步长 RPM */
/* ── 起步助推 (2026-09-30 重做: 取代原"低速启动前馈") ──
 * 目的: 低速起步时两轮静摩擦不同 → 谁先挣脱谁先走 → 车身偏移。
 * 做法: 按轮、按**实测转速**门控的一次性助推(闩锁), 见 apply_start_kick()。 */
#define START_KICK_PWM              0   /* 助推 PWM 大小(起始下限)  调大=起步更猛/更易挣脱静摩擦 */
#define START_KICK_RELEASE_RPM       25   /* 实测转速到该值即开始衰减     调大=助推持续更久 */
#define START_KICK_DECAY             12   /* 转起来后每个 50ms 窗口衰减的 PWM 量
                                           * 60/12 ≈ 5 窗口 ≈ 250ms 软着陆
                                           * 调小=撤得更慢(PID 有更多时间接管) */
#define START_KICK_MIN_SETPOINT_RPM  20   /* 设定点低于该值不助推(小目标不顶飞) 调大=更晚介入 */
#define START_KICK_MAX_MS          2000   /* 助推最长持续时间(轮子卡死保护)  调小=更早交回 PID */

/* ── 左右轮 PWM 偏置 (2026-09-30 新增, 手动补偿两轮机械差异) ──
 * 用途: 补偿两轮静摩擦/减速箱阻力/电机个体差异造成的**直线跑偏**。
 * 规则: 只在"该侧 PWM 与设定点同向"(正在出力驱动)时叠加, 方向随设定点自动变号;
 *       反向出力(滑行/制动)与停车(设定点=0)时**不叠加** → 不影响刹车、不会停不住蠕动。
 * 用法: 车往左偏(左轮偏弱) → LEFT **调大**; 车往右偏 → RIGHT 调大 或 LEFT 调小(可负)。
 * 范围: -40 ~ +40 比较合理(PWM 满量程 100, PID 限幅 ±80)。**调大=该侧更有力**
 * ⚠ 这是**全时段**偏置(起步与巡航都加): 若只有起步不对称、巡航本来是直的,
 *   加偏置会让巡航反而偏向另一侧 —— 那种情况优先用上面的"起步助推"解决。 */
#define WHEEL_PWM_BIAS_LEFT     0
#define WHEEL_PWM_BIAS_RIGHT     0

/* 编码器增量转 RPM×10：rpm10 = delta*600000 / (counts_per_rev*period_ms)。
 * 600000 = 60s/min × 1000ms/s × 10；用 int64_t 防溢出。 */
static int32_t delta_to_rpm10(int32_t delta,
                              uint32_t period_ms,
                              uint32_t counts_per_rev)
{
    if (period_ms == 0U || counts_per_rev == 0U) {
        return 0;
    }
    return (int32_t)(((int64_t)delta * 600000) /
                     ((int64_t)counts_per_rev * period_ms));
}

/* 左右轮 PID 装入默认参数。 */
static void pid_init(pid_inc_t *left_pid, pid_inc_t *right_pid)
{
    pid_inc_init(left_pid, PID_DEFAULT_KP_MILLI, PID_DEFAULT_KI_MILLI,
                 PID_DEFAULT_KD_MILLI, PID_OUTPUT_MIN, PID_OUTPUT_MAX);
    pid_inc_init(right_pid, PID_DEFAULT_KP_MILLI, PID_DEFAULT_KI_MILLI,
                 PID_DEFAULT_KD_MILLI, PID_OUTPUT_MIN, PID_OUTPUT_MAX);
}

/* 目标速度斜坡：每周期最多变化 SPEED_RAMP_STEP_RPM，减少正反转/差速切换冲击。 */
static int32_t ramp_step(int32_t current, int32_t target)
{
    int32_t step = SPEED_RAMP_STEP_RPM;

    if (current < target) {
        current += step;
        if (current > target) {
            current = target;
        }
    } else if (current > target) {
        current -= step;
        if (current < target) {
            current = target;
        }
    }

    return current;
}

/* 起步助推: 按轮、按**实测转速**门控, 每次"起步"(目标由 0 变非 0)只助推一次。
 *   kick_done : 本次起步是否已结束(该轮目标归零/换向时由 set_target 复位)
 *   kick_pwm  : 当前助推下限(0=尚未助推); 该轮转起来后按 START_KICK_DECAY
 *               逐窗口衰减到 0 —— "软着陆", 避免撤助推瞬间掉速又一顿
 *   windows   : 本次助推已持续的 50ms 窗口数(卡死超时保护)
 * 与旧版前馈的区别: 旧版按"设定点误差 >2RPM"门控, 低速段会反复通断(实测
 * "一顿一顿"); 本版每轮只助推一次, 且转速到位后平滑退出。 */
static int32_t apply_start_kick(int32_t pwm,
                                int32_t setpoint_rpm,
                                int32_t measured_rpm,
                                bool enable,
                                bool *kick_done,
                                int16_t *kick_pwm,
                                uint16_t *windows)
{
    if (!enable || kick_done == NULL || kick_pwm == NULL || windows == NULL) {
        return pwm;
    }
    if (*kick_done) {
        return pwm;                                  /* 本次起步已结束 */
    }

    int32_t abs_setpoint = util_abs_i32(setpoint_rpm);

    /* ① 还没起推 → 判断要不要推(目标太小 / 已超时则放弃本次) */
    if (*kick_pwm == 0) {
        if (abs_setpoint < START_KICK_MIN_SETPOINT_RPM ||
            *windows >= (uint16_t)(START_KICK_MAX_MS / SPEED_LOOP_CORE_CONTROL_PERIOD_MS)) {
            *kick_done = true;
            return pwm;
        }
        *kick_pwm = START_KICK_PWM;
    }
    (*windows)++;

    /* ② 该轮已经转起来 → 助推逐窗口衰减(软着陆), 衰减到 0 即结束本次 */
    if (util_abs_i32(measured_rpm) >= START_KICK_RELEASE_RPM) {
        *kick_pwm -= START_KICK_DECAY;
        if (*kick_pwm <= 0) {
            *kick_pwm  = 0;
            *kick_done = true;
            return pwm;
        }
    }

    int32_t sign = (setpoint_rpm > 0) ? 1 : -1;
    /* ③ PID 正在反向出力(滑行/减速) → 让位, 不助推 */
    if (pwm != 0 && ((pwm > 0 && sign < 0) || (pwm < 0 && sign > 0))) {
        return pwm;
    }
    /* ④ 把这一侧 PWM 抬到至少"当前助推下限"(方向随设定点) */
    if (util_abs_i32(pwm) >= *kick_pwm) {
        return pwm;
    }
    return (sign > 0) ? *kick_pwm : -*kick_pwm;
}

/* 左右轮 PWM 偏置: 说明见文件顶部 WHEEL_PWM_BIAS_*。
 * 无输出(pwm==0)、停车(setpoint==0)或反向出力时不凭空叠加, 避免蠕动与干扰制动。 */
static int32_t apply_pwm_bias(int32_t pwm, int32_t setpoint_rpm, int32_t bias)
{
    if (bias == 0 || setpoint_rpm == 0 || pwm == 0) {
        return pwm;
    }
    if ((pwm > 0 && setpoint_rpm < 0) || (pwm < 0 && setpoint_rpm > 0)) {
        return pwm;                     /* 反向出力(滑行/制动) → 不干预 */
    }
    return (pwm > 0) ? (pwm + bias) : (pwm - bias);
}

void speed_loop_core_init(speed_loop_core_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    speed_loop_core_t init = {0};
    *ctx = init;
    pid_init(&ctx->left_pid, &ctx->right_pid);
}

bool speed_loop_core_set_target(speed_loop_core_t *ctx,
                                int32_t left_rpm,
                                int32_t right_rpm)
{
    if (ctx == NULL) {
        return false;
    }

    /* 起步助推闩锁复位: 该轮目标归零(停车)或换向 → 视为"下一次起步"。
     * 注意每 20ms 会重复下发同一个目标, 此处必须只在真正变化时复位。 */
    if (left_rpm == 0 || (left_rpm > 0) != (ctx->left_target_rpm > 0)) {
        ctx->left_kick_done    = false;
        ctx->left_kick_pwm     = 0;
        ctx->left_kick_windows = 0;
    }
    if (right_rpm == 0 || (right_rpm > 0) != (ctx->right_target_rpm > 0)) {
        ctx->right_kick_done    = false;
        ctx->right_kick_pwm     = 0;
        ctx->right_kick_windows = 0;
    }

    ctx->left_target_rpm = left_rpm;
    ctx->right_target_rpm = right_rpm;

    /* 目标为 0/0：立即清零设定点/PWM/并复位 PID，返回 true 要求调用方制动。 */
    if (left_rpm == 0 && right_rpm == 0) {
        ctx->left_setpoint_rpm = 0;
        ctx->right_setpoint_rpm = 0;
        ctx->left_pwm = 0;
        ctx->right_pwm = 0;
        pid_inc_reset(&ctx->left_pid);
        pid_inc_reset(&ctx->right_pid);
        return true;
    }

    return false;
}

void speed_loop_core_get_output(const speed_loop_core_t *ctx,
                                speed_loop_core_output_t *out)
{
    if (ctx == NULL || out == NULL) {
        return;
    }

    out->left_rpm = ctx->left_rpm;
    out->right_rpm = ctx->right_rpm;
    out->left_target_rpm = ctx->left_target_rpm;
    out->right_target_rpm = ctx->right_target_rpm;
    out->left_pwm = ctx->left_pwm;
    out->right_pwm = ctx->right_pwm;
    out->stopped = speed_loop_core_is_stopped(ctx);
    out->brake = out->stopped;
}

bool speed_loop_core_update(speed_loop_core_t *ctx,
                            int32_t left_delta,
                            int32_t right_delta,
                            uint32_t sample_period_ms,
                            uint32_t counts_per_rev,
                            bool start_kick_enable,
                            speed_loop_core_output_t *out)
{
    if (ctx == NULL) {
        return false;
    }

    /* 累计编码器增量，未满 50ms 窗口不执行 PID。 */
    ctx->left_delta_sum += left_delta;
    ctx->right_delta_sum += right_delta;
    ctx->sample_count++;

    if (ctx->sample_count <
        (SPEED_LOOP_CORE_CONTROL_PERIOD_MS / SPEED_LOOP_CORE_SAMPLE_PERIOD_MS)) {
        if (out != NULL) {
            speed_loop_core_get_output(ctx, out);
        }
        return false;
    }

    /* 窗口满：计算 RPM×10 并一阶低通滤波（系数 0.5）。 */
    uint32_t period_ms = ctx->sample_count * sample_period_ms;
    int32_t left_rpm10 = delta_to_rpm10(ctx->left_delta_sum,
                                        period_ms,
                                        counts_per_rev);
    int32_t right_rpm10 = delta_to_rpm10(ctx->right_delta_sum,
                                         period_ms,
                                         counts_per_rev);

    ctx->left_rpm10_filt += (left_rpm10 - ctx->left_rpm10_filt) / 3;
    ctx->right_rpm10_filt += (right_rpm10 - ctx->right_rpm10_filt) / 3;
    ctx->left_delta_sum = 0;
    ctx->right_delta_sum = 0;
    ctx->sample_count = 0;

    /* 目标斜坡 + PID 计算 + 起步助推。 */
    ctx->left_setpoint_rpm = ramp_step(ctx->left_setpoint_rpm,
                                       ctx->left_target_rpm);
    ctx->right_setpoint_rpm = ramp_step(ctx->right_setpoint_rpm,
                                        ctx->right_target_rpm);
    ctx->left_rpm = ctx->left_rpm10_filt / 10;
    ctx->right_rpm = ctx->right_rpm10_filt / 10;

    ctx->left_pwm = pid_inc_compute(&ctx->left_pid,
                                    ctx->left_setpoint_rpm,
                                    ctx->left_rpm);
    ctx->right_pwm = pid_inc_compute(&ctx->right_pid,
                                     ctx->right_setpoint_rpm,
                                     ctx->right_rpm);

    ctx->left_pwm = apply_start_kick(ctx->left_pwm, ctx->left_setpoint_rpm,
        ctx->left_rpm, start_kick_enable, &ctx->left_kick_done,
        &ctx->left_kick_pwm, &ctx->left_kick_windows);
    ctx->right_pwm = apply_start_kick(ctx->right_pwm, ctx->right_setpoint_rpm,
        ctx->right_rpm, start_kick_enable, &ctx->right_kick_done,
        &ctx->right_kick_pwm, &ctx->right_kick_windows);

    /* 左右轮 PWM 偏置(手动机械差异补偿, 见文件顶部 WHEEL_PWM_BIAS_*) */
    ctx->left_pwm  = apply_pwm_bias(ctx->left_pwm,  ctx->left_setpoint_rpm,
                                    WHEEL_PWM_BIAS_LEFT);
    ctx->right_pwm = apply_pwm_bias(ctx->right_pwm, ctx->right_setpoint_rpm,
                                    WHEEL_PWM_BIAS_RIGHT);

    /* 目标与设定点均归零时清输出并复位 PID，确保完全停稳。 */
    if (ctx->left_target_rpm == 0 && ctx->right_target_rpm == 0 &&
        ctx->left_setpoint_rpm == 0 && ctx->right_setpoint_rpm == 0) {
        ctx->left_pwm = 0;
        ctx->right_pwm = 0;
        pid_inc_reset(&ctx->left_pid);
        pid_inc_reset(&ctx->right_pid);
    }

    if (out != NULL) {
        speed_loop_core_get_output(ctx, out);
    }
    return true;   /* 本周期完成了 PID 计算与 PWM 更新 */
}

bool speed_loop_core_is_stopped(const speed_loop_core_t *ctx)
{
    if (ctx == NULL) {
        return true;
    }
    return (ctx->left_target_rpm == 0 && ctx->right_target_rpm == 0 &&
            ctx->left_setpoint_rpm == 0 && ctx->right_setpoint_rpm == 0 &&
            ctx->left_pwm == 0 && ctx->right_pwm == 0);
}
