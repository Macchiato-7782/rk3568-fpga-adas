/**
 * @file    heading_hold.c
 * @brief   航向保持(角度环)实现 —— 原理与调参见 heading_hold.h
 *
 * @details 控制律(两条路共用一个核心):
 *              修正量 = Kp·(目标 − yaw) + ∫ Ki·(目标 − yaw) dt   (限幅 ±YAW_HOLD_MAX_RPM)
 *          符号: 修正量 > 0 表示需要左转(左轮减速 / 右轮加速)。
 *          P 把车拉回目标; I(很小)把"左右轮速不一致/地面不均"这类**恒定扰动**造成的
 *          稳态角度偏差学掉 —— 这正是"始终保持上电角度"和"起步不偏"的关键。
 *          是否修正由**阶段**决定(见 heading_hold.h 的 YAW_HOLD_IN_PHASEn);
 *          ADAS 全程保持走 heading_hold_adas_correction()。
 */
#include "FreeRTOS.h"
#include "task.h"
#include "control/heading_hold.h"
#include "mpu6050/mpu6050.h"

static float      s_boot_yaw   = 0.0f;   /* 上电时的角度(ADAS 全程保持的目标) */
static float      s_ref_yaw    = 0.0f;   /* 动作开始时的航向(阶段3/4 要回到它) */
static float      s_target_yaw = 0.0f;   /* 当前目标航向 */
static float      s_i_term     = 0.0f;   /* 积分项(RPM) */
static bool       s_active     = false;
static int32_t    s_last_corr  = 0;      /* 最近一次实际给出的修正量(调试用) */
static TickType_t s_last_tick  = 0;      /* 上次调用时刻(算积分用的 dt) */

/* 本周期时间步长(秒): 用 tick 差算, 异常(首调用/被长时间抢占)退回 20ms */
static float step_dt(void)
{
    TickType_t now = xTaskGetTickCount();
    float      dt  = (float)((now - s_last_tick) * portTICK_PERIOD_MS) * 0.001f;

    s_last_tick = now;
    if (dt <= 0.0f || dt > 0.2f) {
        dt = 0.02f;
    }
    return dt;
}

/* P + I 核心: 按当前误差算修正量, 并累积积分(带死区 + 抗饱和限幅) */
static int32_t pi_step(float dt)
{
    float e = s_target_yaw - mpu6050_get_yaw();     /* >0 = 目标在左侧 */
    float a = (e < 0.0f) ? -e : e;
    float c;

    /* 死区内不再累积积分(抑制陀螺噪声把积分养大), 但已攒的积分继续起作用 */
    if (a > ((float)YAW_HOLD_DEADBAND_MDEG / 1000.0f)) {
        s_i_term += (float)YAW_HOLD_KI_RPM_PER_DEG_S * e * dt;
        if (s_i_term > (float)YAW_HOLD_I_MAX_RPM) {
            s_i_term = (float)YAW_HOLD_I_MAX_RPM;
        } else if (s_i_term < -(float)YAW_HOLD_I_MAX_RPM) {
            s_i_term = -(float)YAW_HOLD_I_MAX_RPM;
        }
    }

    c = (e * (float)YAW_HOLD_KP_RPM_PER_DEG) + s_i_term;
    if (c > (float)YAW_HOLD_MAX_RPM) {
        c = (float)YAW_HOLD_MAX_RPM;                /* 限幅, 防止差速拉爆 */
    } else if (c < -(float)YAW_HOLD_MAX_RPM) {
        c = -(float)YAW_HOLD_MAX_RPM;
    }

    s_last_corr = (int32_t)(c * (float)YAW_HOLD_SIGN);
    return s_last_corr;
}

/* 目标 = 当前航向 (阶段2: 锁住入弯后的斜向航向) */
static void target_current(void)
{
    s_target_yaw = mpu6050_get_yaw();
    s_i_term     = 0.0f;                /* 换目标 → 积分清零, 防止旧偏差带进新目标 */
}

/* 目标 = 动作开始前的航向 (阶段3/4: 回转对准 + 直行保持) */
static void target_ref(void)
{
    s_target_yaw = s_ref_yaw;
    s_i_term     = 0.0f;
}

void heading_hold_boot_capture(void)
{
    s_boot_yaw   = mpu6050_get_yaw();   /* 上电时的角度(调用前 yaw 已归零) */
    s_ref_yaw    = s_boot_yaw;
    s_target_yaw = s_boot_yaw;
    s_i_term     = 0.0f;
    s_last_corr  = 0;
    s_active     = true;
}

void heading_hold_target_boot(void)
{
    if (s_target_yaw != s_boot_yaw) {
        s_target_yaw = s_boot_yaw;      /* 目标真的变了才清积分 */
        s_i_term     = 0.0f;            /* (保留已学到的"轮速差"补偿) */
    }
    s_active = true;
}

void heading_hold_hold_ref(void)
{
    if (s_target_yaw != s_ref_yaw) {
        s_target_yaw = s_ref_yaw;       /* 目标真的变了才清积分 */
        s_i_term     = 0.0f;            /* (保留已学到的"轮速差"补偿) */
    }
    s_active = true;
}

void heading_hold_start(void)
{
    s_ref_yaw    = mpu6050_get_yaw();
    s_target_yaw = s_ref_yaw;
    s_i_term     = 0.0f;
    s_last_corr  = 0;
    s_active     = true;
}

void heading_hold_stop(void)
{
    s_active    = false;
    s_i_term    = 0.0f;
    s_last_corr = 0;
}

void heading_hold_on_phase_change(int phase)
{
    switch (phase) {
    case 2:
        target_current();       /* 只有 YAW_HOLD_IN_PHASE2=1 时才会用到这个目标 */
        break;
    case 3:
    case 4:
        target_ref();           /* ★回转与直行都以"变道前的航向"为目标 */
        break;
    default:
        break;                  /* 阶段1/5 不改目标(阶段1 已由 start 设成参考) */
    }
}

float heading_hold_error_deg(void)
{
    /* >0 = 目标在左侧, 车头偏右, 需要左转 */
    return s_target_yaw - mpu6050_get_yaw();
}

bool heading_hold_aligned(void)
{
    float e, a, r;

    if (!s_active) {
        return true;                    /* 没启用航向保持 → 不阻塞收尾流程 */
    }
    e = heading_hold_error_deg();
    a = (e < 0.0f) ? -e : e;
    if (a >= ((float)YAW_HOLD_DONE_MDEG / 1000.0f)) {
        return false;
    }
    /* 还要"基本不转"才算对准 —— 否则带着角速度去刹车, 一定会滑过头 */
    r = mpu6050_get_yaw_rate();
    if (r < 0.0f) {
        r = -r;
    }
    return (r < YAW_HOLD_DONE_RATE_DPS);
}

int32_t heading_hold_last_correction_rpm(void)
{
    return s_last_corr;
}

int32_t heading_hold_ff_scale_permille(void)
{
#if !YAW_HOLD_ENABLE || !YAW_HOLD_IN_PHASE3
    return 1000;                        /* 阶段3 不修正 → 保持纯开环 */
#else
    float   e, a;
    int32_t span = YAW_HOLD_FF_FULL_MDEG - YAW_HOLD_FF_ZERO_MDEG;

    if (!s_active || span <= 0) {
        return 1000;
    }
    e = heading_hold_error_deg();
    a = (e < 0.0f) ? -e : e;

    if (a <= ((float)YAW_HOLD_FF_ZERO_MDEG / 1000.0f)) {
        return 0;                       /* 已经很近了 → 开环差速完全松开 */
    }
    if (a >= ((float)YAW_HOLD_FF_FULL_MDEG / 1000.0f)) {
        return 1000;                    /* 还差得远 → 保持调好的开环差速 */
    }
    return (int32_t)(((a * 1000.0f) - (float)YAW_HOLD_FF_ZERO_MDEG) *
                     1000.0f / (float)span);
#endif
}

int32_t heading_hold_correction_for_phase(int phase)
{
    bool use = false;
    float dt;

#if !YAW_HOLD_ENABLE
    (void)phase;
    s_last_corr = 0;
    return 0;
#else
    switch (phase) {
#if YAW_HOLD_IN_PHASE1
    case 1: use = true; break;
#endif
#if YAW_HOLD_IN_PHASE2
    case 2: use = true; break;
#endif
#if YAW_HOLD_IN_PHASE3
    case 3: use = true; break;
#endif
#if YAW_HOLD_IN_PHASE4
    case 4: use = true; break;
#endif
    default: break;
    }

    if (!use || !s_active) {
        s_last_corr = 0;
        return 0;
    }

    dt = step_dt();
    return pi_step(dt);
#endif  /* YAW_HOLD_ENABLE */
}

int32_t heading_hold_steady_correction(int32_t base_rpm)
{
#if !YAW_HOLD_ENABLE || !YAW_HOLD_ADAS_ENABLE
    (void)base_rpm;
    s_last_corr = 0;
    return 0;
#else
    float dt = step_dt();

    if (!s_active || base_rpm < YAW_HOLD_MIN_BASE_RPM) {
        s_i_term    = 0.0f;             /* 低速/停车: 清积分, 免得攒着劲突然窜出去 */
        s_last_corr = 0;
        return 0;
    }
    return pi_step(dt);
#endif
}
