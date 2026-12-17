/**
 * @file    app_tasks.c
 * @brief   Speed + Lane-Change: 三模式状态机 (IDLE/TASK2/TASK4)
 *
 * @details 上电 IDLE 待机, 按钮一(PA18)→TASK2 变道计时
 *          (左转→直行→右转回正), 按钮二(PB14)→TASK4 直线运动.
 *          lf_task(20ms): 按键+状态机+模式任务步进, 消抖=20ms.
 *          oled_task(50ms): 纯渲染, 20FPS.
 *          控制链路:
 *          TIMER_0 (10ms) → speed_loop_task → speed_service → tb6612
 */

#include "FreeRTOS.h"
#include "task.h"
#include "ti_msp_dl_config.h"
#include "task/app_tasks.h"
#include "led/led.h"
#include "led/key.h"
#include "oled/oled.h"
#include "encoder/encoder.h"
#include "service/speed_service.h"
#include "common/util.h"
#include "UART/uart0.h"
#include "control/line_follow_task1.h"
#include "control/line_follow_task2.h"
#include "control/line_follow_task4.h"
#include "control/line_follow_task5.h"
#include "wireless/wireless.h"
#include "gray/gray.h"
#include "laser/laser_uart.h"
#include "beep/beep.h"
#include "ws2812/ws2812.h"
#include "mpu6050/mpu6050.h"
#include "control/heading_hold.h"
#include "adas/adas_link.h"
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#define SPEED_DEBUG_PRINT_ENABLE  0

/* 激光距离保护阈值: 仅当【数据合法 且 d < 该值(mm)】时停车并鸣叫;
 * 数据恢复到 >= 该值(或数据无效)则自动续行.
 *   调大=更早停(离障碍更远)  调小=更贴近才停 */
#define LASER_STOP_MM             350

/* 去抖确认时长: 避免读数抖动导致"停一下-走一下"反复切换
 *   连续危险 >= LASER_HOLD_CONFIRM_MS 才真正停车
 *   连续恢复 >= LASER_RELEASE_CONFIRM_MS 才真正放行
 *   调大=更迟钝但更稳(不顿挫)  调小=反应更快但可能顿挫 */
#define LASER_HOLD_CONFIRM_MS     400
#define LASER_RELEASE_CONFIRM_MS  300

/* ADAS 报警最长连续鸣叫时长 ms: 超过后自动静音(灯仍按帧联动)
 *   调大=响更久  调小=更快安静下来; 报警消失后重新计时 */
#define ALARM_BEEP_MAX_MS         3000

/* ── ADAS 报警分级 (2026-09-30 依《ADAS 串口帧说明 v1.2》§3.4 修改) ──
 * **急促档**(蜂鸣器快节奏 + 刹车灯快闪, 二者共用同一 tick 网格 → 声光同步)只在
 * "真危险"时触发:
 *     alarm = 3 行人危险
 *     alarm = 4 前车危险(碰撞; 主机侧触发后保持 ≥1.5s)
 * **普通档**(蜂鸣器普通节奏 120/280ms, 刹车灯不快闪)适用于其余情形:
 *     alarm = 1 闯红灯 / 2 实线变道 / 5 侧方来车 / 6 超速 / 7 前方障碍物 / 未知非 0 值,
 *     以及 急刹 state=9/10 但 alarm=0 的情形
 *     (说明 §3.4: "前车过近/贴脸点刹" = state=10 + alarm=0, **不占用报警通道**)
 * 注: v1.2 帧格式与解析层无需改动, 这里只改"分级"。 */
#define ADAS_ALARM_URGENT_PED       3    /* 行人危险 → 急促档 */
#define ADAS_ALARM_URGENT_FCW       4    /* 前车危险(碰撞) → 急促档 */

/* alarm 是否属于"真危险"(决定急促/普通档; 蜂鸣器与刹车灯共用本判定, 保证声光一致) */
static bool adas_alarm_is_urgent(uint8_t alarm)
{
    return (alarm == ADAS_ALARM_URGENT_PED || alarm == ADAS_ALARM_URGENT_FCW);
}

/* ── MPU6050 采样任务 (2026-09-30 新增 / 2026-10-10 改为常驻) ──
 *   MPU_TASK_ENABLE : 1 = 启动 mpu_task: 100Hz(PA7 Data-Ready 中断驱动)采样 +
 *                     **yaw 积分** —— 航向保持(§4.10)依赖它, 关掉就没有 yaw
 *   MPU_PRINT_ENABLE: 1 = 同时往 UART0 打调试数据(平时可关掉省串口带宽)
 *   MPU_PRINT_MS    : 打印周期 ms */
#define MPU_TASK_ENABLE     1
#define MPU_PRINT_ENABLE    1
#define MPU_PRINT_MS        200

/* ═══════════════════════════════════════════════════════════
 *  文件级全局 (任务间共享)
 * ═══════════════════════════════════════════════════════════ */
static TaskHandle_t g_speed_loop_task_handle = NULL;
static TaskHandle_t g_mpu_task_handle = NULL;   /* MPU6050 Data-Ready 中断要通知的任务 */
static bool     g_stop_requested = false;
static app_mode_t g_mode = APP_MODE_IDLE;
static uint8_t    g_menu_sel = 0;  /* 菜单光标: 0=Task1, 1=Task2, 2=Task4, 3=Task5 */

/* ── 任务运行状态 (lf_task 写, oled_task 读) ── */
static bool     g_task1_active = false;
static bool     g_task1_auto_stopped = false;
static uint32_t g_task1_tenths = 0;
static TickType_t g_task1_start_ticks = 0;
static bool     g_task2_active = false;
static bool     g_task2_auto_stopped = false;
static uint32_t g_task2_tenths = 0;
static TickType_t g_task2_start_ticks = 0;
static bool     g_task4_active = false;
static bool     g_task4_auto_stopped = false;
static uint32_t g_task4_tenths = 0;
static TickType_t g_task4_start_ticks = 0;
static bool     g_task5_active = false;
static bool     g_task5_auto_stopped = false;
static uint32_t g_task5_tenths = 0;
static TickType_t g_task5_start_ticks = 0;

/* ── 按键边沿检测 ── */
static bool g_btn1_prev = false;
static bool g_btn2_prev = false;

/* ── 激光距离保护(动态闸门 + 去抖确认) ── */
static bool       g_laser_hold = false;      /* true=正在距离保护停车中 */
static TickType_t g_laser_hold_tick = 0;     /* 保护进入时刻, 用于恢复时平移 */
static bool       g_hazard_pending = false;  /* 危险条件已持续中 */
static TickType_t g_hazard_tick = 0;         /* 危险条件起始 tick */
static bool       g_safe_pending = false;    /* 恢复条件已持续中 */
static TickType_t g_safe_tick = 0;           /* 恢复条件起始 tick */

/* ── ADAS 报警鸣叫限时 ── */
static bool       g_alarm_was = false;       /* 报警是否已开始计时 */
static TickType_t g_alarm_tick = 0;          /* 报警起始时刻 */

/* ── ADAS 接管运动 (智驾使能后由决策帧驱动) ── */
#define ADAS_CRUISE_RPM   200    /* ADAS 直行速度 RPM   调大=更快 调小=更稳 */
#define ADAS_RAMP_STEP    20     /* 加减速斜坡 RPM/20ms */
static bool     g_adas_manual_exit = false;  /* 用户按键退出 ADAS, 直到 b0=0 再重新武装 */
static bool     g_adas_mn_active = false;    /* 正在执行变道动作 */
static int8_t   g_adas_mn_dir = 0;           /* -1=左变道(Task2) +1=右变道(Task1) */
static uint8_t  g_adas_prev_state = 0xFF;    /* 上一帧 state (用于上升沿触发) */
static int32_t  g_adas_L = 0, g_adas_R = 0;  /* ADAS 直行时的斜坡跟踪值 */

/* 复位距离保护状态 (进入/退出任务时调用) */
static void laser_hold_reset(void)
{
    g_laser_hold = false;
    g_hazard_pending = false;
    g_safe_pending = false;
    /* 蜂鸣器统一在 lf_task 里仲裁(本地距离保护 || ADAS 报警), 此处不直接关 */
}

/* ── "车辆当前是否应当行驶" ──
 * 仅在此为 true 时才允许激光距离保护触发停车/鸣叫:
 *   - 待机(IDLE)、任务已完成/已自动停车、ADAS 未授权或停车类状态 → false
 *   - 保护进行中(已停车)不会因此判为 false, 保护仍然保持 ✓ */
static bool app_drive_intent(void)
{
    switch (g_mode) {
    case APP_MODE_TASK1:
        return (g_task1_active && !g_task1_auto_stopped);
    case APP_MODE_TASK2:
        return (g_task2_active && !g_task2_auto_stopped);
    case APP_MODE_TASK4:
        return (g_task4_active && !g_task4_auto_stopped);
    case APP_MODE_TASK5:
        return (g_task5_active && !g_task5_auto_stopped);
    case APP_MODE_ADAS: {
        adas_frame_t af;
        adas_get_frame(&af);
        if (!adas_link_ok() || !adas_driving_enabled()) return false;
        switch (af.state) {           /* 仅行驶类状态需要距离保护 */
        case 1: case 4: case 5: case 6: case 7: case 8:
            return true;
        default:
            return false;
        }
    }
    case APP_MODE_IDLE:
    default:
        return false;
    }
}

/* ADAS 直行/减速: 斜坡逼近目标速度并下发
 * 加速是否跳过斜坡由 app_tasks.h 的 APP_START_NO_RAMP 决定; 减速始终走斜坡 */
static void adas_ramp_to(int32_t tgt_L, int32_t tgt_R)
{
#if APP_START_NO_RAMP
    if (tgt_L >= g_adas_L) { g_adas_L = tgt_L; }            /* 提速: 直接下发 */
    else { g_adas_L -= ADAS_RAMP_STEP; if (g_adas_L < tgt_L) g_adas_L = tgt_L; }
    if (tgt_R >= g_adas_R) { g_adas_R = tgt_R; }
    else { g_adas_R -= ADAS_RAMP_STEP; if (g_adas_R < tgt_R) g_adas_R = tgt_R; }
#else
    if (g_adas_L < tgt_L) { g_adas_L += ADAS_RAMP_STEP; if (g_adas_L > tgt_L) g_adas_L = tgt_L; }
    else                  { g_adas_L -= ADAS_RAMP_STEP; if (g_adas_L < tgt_L) g_adas_L = tgt_L; }
    if (g_adas_R < tgt_R) { g_adas_R += ADAS_RAMP_STEP; if (g_adas_R > tgt_R) g_adas_R = tgt_R; }
    else                  { g_adas_R -= ADAS_RAMP_STEP; if (g_adas_R < tgt_R) g_adas_R = tgt_R; }
#endif
    /* ★ ADAS 全程航向保持 (2026-10-10 用户要求): 目标 = 上电时的角度
     *   每个周期把陀螺角度环(P+I)的修正叠到左右轮上:
     *     - 左右轮实际转速不一致 / 地面不均造成的偏航 → 持续吃掉, 全程朝上电方向走
     *     - 从 0 起步提速时同样生效 → 起步不再歪
     *   基础速度低于 YAW_HOLD_MIN_BASE_RPM 时不动(防在原地打转);
     *   变道动作期间由 lf_task1/2 的阶段逻辑接管, 不会走到这里。 */
#if YAW_HOLD_ADAS_ENABLE
    {
        int32_t out_L = g_adas_L;
        int32_t out_R = g_adas_R;
        int32_t corr;

        heading_hold_target_boot();
        corr   = heading_hold_steady_correction((out_L + out_R) / 2);
        out_L -= corr;                      /* corr > 0 = 需要左转 */
        out_R += corr;
        app_tasks_set_wheel_speed_target(out_L, -out_R);
    }
#else
    app_tasks_set_wheel_speed_target(g_adas_L, -g_adas_R);
#endif
}

/* ADAS 运动状态机 (每 20ms 调用一次; 使能/链路已在调用处判定) */
static void adas_motion_step(const adas_frame_t *af)
{
    /* ① 变道动作执行中: 交给 lf_task1/2 模块跑完(它们内部按时间分阶段) */
    if (g_adas_mn_active) {
        if (g_adas_mn_dir < 0) {
            lf_task2_step();
            if (lf_task2_get_phase() == 0 || lf_task2_get_phase() == 5 ||
                lf_task2_is_done()) {
                g_adas_mn_active = false;      /* 变道结束 → 回到直行 */
                g_adas_L = g_adas_R = 0;
            }
        } else {
            lf_task1_step();
            if (lf_task1_get_phase() == 0 || lf_task1_get_phase() == 5 ||
                lf_task1_is_done()) {
                g_adas_mn_active = false;
                g_adas_L = g_adas_R = 0;
            }
        }
        return;
    }

    /* ② 变道触发: state 上升沿到 5(左)/6(右) 才触发一次
     *    (state 停在 5/6 期间不重复触发; 7/8 实线/侧方有车 → 不新起动作) */
    if (af->state != g_adas_prev_state &&
        (af->state == 5 || af->state == 6) &&
        (af->state != 7 && af->state != 8)) {
        if (af->state == 5) {
            lf_task2_init(0);                  /* 左变道 */
            g_adas_mn_dir = -1;
        } else {
            lf_task1_init(0);                  /* 右变道 */
            g_adas_mn_dir = +1;
        }
        g_adas_mn_active = true;
        return;                                /* 本周期交给动作模块 */
    }

    /* ③ 常速/停车: 按 state 决定目标速度 */
    switch (af->state) {
    case 1:   /* S_DRIVE 正常行驶 */
    case 4:   /* S_SIGNAL_RUN 闯红灯(报警但继续走) */
    case 7:   /* S_BLOCKED 实线拒绝变道 → 保持直行 */
    case 8:   /* S_SIDE_WARN 侧方有车 → 保持直行 */
    case 5:   /* S_TURN_L: 变道动作已完成但状态未切换 → 继续直行等待 */
    case 6:   /* S_TURN_R: 同上 */
        adas_ramp_to(ADAS_CRUISE_RPM, ADAS_CRUISE_RPM);
        break;

    case 2:   /* S_DECEL 减速中 (斜坡减速) */
    case 3:   /* S_RED_STOP 红灯停车 */
    case 11:  /* S_STOP 停车等待 */
    case 0:   /* S_INIT 启动 */
    default:
        adas_ramp_to(0, 0);
        break;
    }
}

/* ═══════════════════════════════════════════════════════════
 *  对外 API
 * ═══════════════════════════════════════════════════════════ */

/* 全局速度比例缩放: 参数见 app_tasks.h 的 APP_SPEED_SCALE_PCT。
 * 全工程所有目标速度 (Task1/2/4/5 与 ADAS) 都从这里出去, 所以一处生效。
 * 注意: app_tasks_request_stop() 走 speed_service_set_target(0,0) 直连,
 *       不经过本函数 —— 停车永远是硬零, 与比例无关。 */
static int32_t app_speed_scale(int32_t rpm)
{
#if APP_SPEED_SCALE_PCT == 100
    return rpm;                                     /* 原速: 不参与运算, 零开销 */
#else
    return (int32_t)((rpm * (int32_t)APP_SPEED_SCALE_PCT) / 100);
#endif
}

bool app_tasks_set_wheel_speed_target(int32_t left_rpm, int32_t right_rpm)
{
    return speed_service_set_target(app_speed_scale(left_rpm),
                                    app_speed_scale(right_rpm));
}

bool app_tasks_get_wheel_speed(app_wheel_speed_t *out)
{
    speed_service_state_t state;
    if (out == NULL || !speed_service_get_state(&state)) return false;
    out->left_rpm = state.left_rpm;
    out->right_rpm = state.right_rpm;
    out->left_target_rpm = state.left_target_rpm;
    out->right_target_rpm = state.right_target_rpm;
    out->stopped = state.stopped;
    return true;
}

void app_tasks_request_stop(void)
{
    g_stop_requested = true;
    (void)speed_service_set_target(0, 0);
}

bool app_tasks_is_stop_requested(void)
{
    return g_stop_requested;
}

void app_tasks_clear_stop_requested(void)
{
    g_stop_requested = false;
}

app_mode_t app_tasks_get_mode(void) { return g_mode; }
void app_tasks_set_mode(app_mode_t mode) { g_mode = mode; }

/* ═══════════════════════════════════════════════════════════
 *  任务入口
 * ═══════════════════════════════════════════════════════════ */

static void led_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) { led_toggle(); vTaskDelay(pdMS_TO_TICKS(500)); }
}

static void speed_loop_task(void *pvParameters)
{
    (void)pvParameters;
    NVIC_SetPriority(TIMER_0_INST_INT_IRQN, 3);
    NVIC_ClearPendingIRQ(TIMER_0_INST_INT_IRQN);
    NVIC_EnableIRQ(TIMER_0_INST_INT_IRQN);
    DL_TimerG_startCounter(TIMER_0_INST);
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        speed_service_step_10ms();
    }
}

/* lf_task: 20ms 周期 — 按键消抖(20ms) + 菜单选择 + 任务执行 + 停车检测 + 模式任务步进 */
static void lf_task(void *pvParameters)
{
    (void)pvParameters;
    for (;;) {
        /* ── ADAS 链路: 维护看门狗 (500ms 无有效帧 → 链路失效) ── */
        adas_poll();
        /* ADAS 已接管但未使能行驶(flags.b0=0) 或 看门狗超时 → 电机必须停 */
        bool adas_block = adas_link_engaged() &&
                          (!adas_link_ok() || !adas_driving_enabled());
        if (adas_block) {
            app_tasks_request_stop();
        }

        /* ── ADAS 自动接管: 智驾使能(flags.b0=1 且链路正常) → 进入 ADAS 模式 ── */
        if (g_mode != APP_MODE_ADAS && adas_driving_enabled() &&
            !g_adas_manual_exit) {
            /* 退出任何本地任务, 清动作状态 */
            g_task1_active = false; g_task1_auto_stopped = false;
            g_task2_active = false; g_task2_auto_stopped = false;
            g_task4_active = false; g_task4_auto_stopped = false;
            g_task5_active = false; g_task5_auto_stopped = false;
            g_adas_L = g_adas_R = 0;
            g_adas_mn_active = false;
            g_adas_prev_state = 0xFF;
            laser_hold_reset();
            g_mode = APP_MODE_ADAS;
            uart0_sendStr("ADAS: engaged (auto mode)\r\n");
            OLED_Clear();
        }
        if (!adas_driving_enabled() && !adas_link_ok()) {
            g_adas_manual_exit = false;      /* ADAS 关闭/失联 → 重新武装自动接管 */
        }

        /* ── ADAS 模式运动分派 (急刹 state=9/10 → 立即停; 失能/失联 → 停) ── */
        if (g_mode == APP_MODE_ADAS) {
            adas_frame_t af;
            adas_get_frame(&af);
            bool estop = (af.state == 9 || af.state == 10);

            if (!adas_link_ok() || !adas_driving_enabled() ||
                estop || g_laser_hold) {
                g_adas_mn_active = false;    /* 取消/放弃变道动作 */
                g_adas_L = g_adas_R = 0;
                app_tasks_request_stop();    /* 立即零目标(急刹/失能/失联) */
            } else {
                if (g_stop_requested) {
                    app_tasks_clear_stop_requested();   /* 恢复行驶 */
                }
                adas_motion_step(&af);
            }
            g_adas_prev_state = af.state;
        }

        /* ── 按键: 20ms 消抖(1次即确认) ── */
        bool btn1_now = key_read_btn1();
        bool btn2_now = key_read_btn2();
        bool btn1_press = btn1_now && !g_btn1_prev;
        bool btn2_press = btn2_now && !g_btn2_prev;
        g_btn1_prev = btn1_now;
        g_btn2_prev = btn2_now;

        /* ── 菜单模式: 按钮一切换光标, 按钮二执行任务 ── */
        if (g_mode == APP_MODE_IDLE) {
            if (btn1_press) {
                g_menu_sel = (g_menu_sel + 1) % 4;
            }
            if (btn2_press && !adas_block) {     /* ADAS 未授权时禁止启动任务 */
                switch (g_menu_sel) {
                case 0: /* 执行 Task1 (右变道: 右转→直行→左转回正) */
                    g_mode = APP_MODE_TASK1;
                    app_tasks_clear_stop_requested();
                    g_task1_start_ticks = xTaskGetTickCount();
                    g_task1_active = true;
                    g_task1_auto_stopped = false;
                    g_task1_tenths = 0;
                    lf_task1_init(0);
                    break;
                case 1: /* 执行 Task2 (左变道: 左转→直行→右转回正) */
                    g_mode = APP_MODE_TASK2;
                    app_tasks_clear_stop_requested();
                    g_task2_start_ticks = xTaskGetTickCount();
                    g_task2_active = true;
                    g_task2_auto_stopped = false;
                    g_task2_tenths = 0;
                    lf_task2_init(0);
                    break;
                case 2: /* 执行 Task4 */
                    g_mode = APP_MODE_TASK4;
                    app_tasks_clear_stop_requested();
                    g_task4_start_ticks = xTaskGetTickCount();
                    g_task4_active = true;
                    g_task4_auto_stopped = false;
                    g_task4_tenths = 0;
                    lf_task4_init();
                    break;
                case 3: /* 执行 Task5 */
                    g_mode = APP_MODE_TASK5;
                    app_tasks_clear_stop_requested();
                    g_task5_start_ticks = xTaskGetTickCount();
                    g_task5_active = true;
                    g_task5_auto_stopped = false;
                    g_task5_tenths = 0;
                    lf_task5_init(0);
                    break;
                }
            }
            /* 进入任务前清空屏幕并立即刷新; 复位距离保护与报警音 */
            if (btn2_press) {
                laser_hold_reset();
                OLED_Clear();
            }
        } else {
            /* ── 任务运行中: 按钮二返回菜单 (ADAS 模式下=手动退出接管) ── */
            if (btn2_press) {
                if (g_mode == APP_MODE_ADAS) {
                    g_adas_manual_exit = true;   /* 直到 ADAS 关闭/失联才重新自动接管 */
                    g_adas_mn_active = false;
                    g_adas_L = g_adas_R = 0;
                    uart0_sendStr("ADAS: manual exit\r\n");
                }
                g_task1_active = false;
                g_task1_auto_stopped = false;
                g_task2_active = false;
                g_task2_auto_stopped = false;
                g_task4_active = false;
                g_task4_auto_stopped = false;
                g_task5_active = false;
                g_task5_auto_stopped = false;
                g_mode = APP_MODE_IDLE;
                app_tasks_request_stop();
                laser_hold_reset();
                OLED_Clear();
            }
        }

        /* ── 距离保护(动态闸门+去抖):
         *   仅在"车辆应当行驶"(app_drive_intent)时才会触发;
         *   车辆本身不需要行驶(待机/任务完成/ADAS未授权) → 不触发, 并立即解除已有保护 ── */
        if (g_mode != APP_MODE_IDLE) {
            uint16_t dmm = 0;
            bool valid  = laser_get_distance_mm(&dmm);
            bool hazard = (valid && dmm < LASER_STOP_MM);
            bool intent = app_drive_intent();

            if (!g_laser_hold) {
                if (!intent) {
                    g_hazard_pending = false;    /* 不在行驶需求中: 不触发保护 */
                } else if (hazard) {
                    if (!g_hazard_pending) {
                        g_hazard_pending = true;
                        g_hazard_tick = xTaskGetTickCount();
                    } else if ((xTaskGetTickCount() - g_hazard_tick) >=
                               pdMS_TO_TICKS(LASER_HOLD_CONFIRM_MS)) {
                        /* 确认危险: 停车 + 鸣叫 */
                        g_laser_hold = true;
                        g_hazard_pending = false;
                        g_safe_pending = false;
                        g_laser_hold_tick = xTaskGetTickCount();
                        app_tasks_request_stop();
                        {
                            char b[56];
                            snprintf(b, sizeof(b),
                                     "LASER HOLD at %u mm (<%d, %dms)\r\n",
                                     (unsigned)dmm, (int)LASER_STOP_MM,
                                     (int)LASER_HOLD_CONFIRM_MS);
                            uart0_sendStr(b);
                        }
                    }
                } else {
                    g_hazard_pending = false;    /* 危险未持续: 清确认计时 */
                }
            } else {
                if (!intent) {
                    /* 车辆已不需要行驶(任务结束/ADAS停车或未授权) → 直接解除, 不鸣叫 */
                    g_laser_hold = false;
                    g_hazard_pending = false;
                    g_safe_pending = false;
                    uart0_sendStr("LASER HOLD cleared (car idle)\r\n");
                } else if (!hazard) {
                    if (!g_safe_pending) {
                        g_safe_pending = true;
                        g_safe_tick = xTaskGetTickCount();
                    } else if ((xTaskGetTickCount() - g_safe_tick) >=
                               pdMS_TO_TICKS(LASER_RELEASE_CONFIRM_MS)) {
                        /* 确认恢复: 解除停车, 平移时间轴后继续行驶 */
                        TickType_t paused = xTaskGetTickCount() - g_laser_hold_tick;
                        g_laser_hold = false;
                        g_safe_pending = false;
                        if (g_mode == APP_MODE_TASK1) {
                            lf_task1_shift_tick(paused);
                            g_task1_start_ticks += paused;
                        } else if (g_mode == APP_MODE_TASK2) {
                            lf_task2_shift_tick(paused);
                            g_task2_start_ticks += paused;
                        } else if (g_mode == APP_MODE_TASK4) {
                            lf_task4_shift_tick(paused);
                        } else if (g_mode == APP_MODE_TASK5) {
                            lf_task5_shift_tick(paused);
                        }
                        app_tasks_clear_stop_requested();
                        {
                            char b[48];
                            snprintf(b, sizeof(b), "LASER RESUME (%ums ok)\r\n",
                                     (int)LASER_RELEASE_CONFIRM_MS);
                            uart0_sendStr(b);
                        }
                    }
                } else {
                    g_safe_pending = false;      /* 又变危险: 清恢复计时 */
                }
            }
        }

        /* ── 各模式停车检测 (距离保护期间冻结, 避免把"暂停"当成"完成/超时") ── */
        if (!g_laser_hold) {

        /* ── TASK1 停车检测: 右变道完成自动停, 另有 20s 超时兜底 ── */
        if (g_task1_active && !g_task1_auto_stopped) {
            g_task1_tenths = (uint32_t)((xTaskGetTickCount() - g_task1_start_ticks) / 100);
            if (!g_stop_requested) {
                if (g_task1_tenths >= 200 || lf_task1_is_done()) {
                    if (g_task1_tenths > 200) g_task1_tenths = 200;
                    g_task1_auto_stopped = true;
                    app_tasks_request_stop();
                }
            } else {
                g_task1_auto_stopped = true;
            }
        }

        /* ── TASK2 停车检测: 变道完成自动停, 另有 20s 超时兜底 ── */
        if (g_task2_active && !g_task2_auto_stopped) {
            g_task2_tenths = (uint32_t)((xTaskGetTickCount() - g_task2_start_ticks) / 100);
            if (!g_stop_requested) {
                if (g_task2_tenths >= 200 || lf_task2_is_done()) {
                    if (g_task2_tenths > 200) g_task2_tenths = 200;
                    g_task2_auto_stopped = true;
                    app_tasks_request_stop();
                }
            } else {
                g_task2_auto_stopped = true;
            }
        }

        /* ── TASK4 停车检测 ── */
        if (g_task4_active && !g_task4_auto_stopped) {
            TickType_t tt = lf_task4_get_timer_tick();
            if (tt != 0) {
                g_task4_tenths = (uint32_t)((xTaskGetTickCount() - tt) / 100);
            }
            if (lf_task4_is_done()) {
                g_task4_auto_stopped = true;
                app_tasks_request_stop();
            }
        }

        /* ── TASK5 停车检测 ── */
        if (g_task5_active && !g_task5_auto_stopped) {
            TickType_t tt = lf_task5_get_timer_tick();
            if (tt != 0) {
                g_task5_tenths = (uint32_t)((xTaskGetTickCount() - tt) / 100);
            }
            if (lf_task5_is_done()) {                   /* ★ 动作跑完(停车斜坡走完) → 收尾 */
                g_task5_auto_stopped = true;
                app_tasks_request_stop();
            } else if (!g_stop_requested) {
                if (tt != 0 && g_task5_tenths >= 300) {
                    if (g_task5_tenths > 300) g_task5_tenths = 300;
                    g_task5_auto_stopped = true;
                    app_tasks_request_stop();
                }
            } else {
                g_task5_auto_stopped = true;
            }
        }

        }   /* end if (!g_laser_hold) */

        /* ── 模式任务步进 ──
         * 停车期间(距离保护/已完成/ADAS未授权)不下发速度, 保持零目标制动状态. */
        if (!g_stop_requested) {
            if (g_mode == APP_MODE_TASK1) {
                if (!g_task1_auto_stopped) lf_task1_step();
            } else if (g_mode == APP_MODE_TASK2) {
                lf_task2_step();
            } else if (g_mode == APP_MODE_TASK4) {
                if (!g_task4_auto_stopped) lf_task4_step();
            } else if (g_mode == APP_MODE_TASK5) {
                if (!g_task5_auto_stopped) lf_task5_step();
            }
        }

        /* ── 蜂鸣器统一仲裁 ──
         *   音源1: 本地激光距离保护 (g_laser_hold) —— 不受限时, 障碍移开/车辆停止即静音
         *   音源2: ADAS 报警 alarm≠0 或 急刹状态 state=9/10 —— 只要求"链路正常",
         *          与 flags.b0(智驾使能) 无关(规格: 报警通道与灯无关),
         *          所以静态演示(M2/M3, b0=0)下报警同样会响;
         *          连续鸣叫超过 ALARM_BEEP_MAX_MS 自动静音(避免"关不掉")
         *   节奏  : ★ alarm=3/4(行人危险/前车危险) → 急促;
         *          其余(含 state=9/10 但 alarm=0 的"贴脸点刹") → 普通 ── */
        {
            adas_frame_t af;
            adas_get_frame(&af);

            bool link       = adas_link_ok();
            bool hard_brake = link && (af.state == 9 || af.state == 10);
            bool urgent     = link && adas_alarm_is_urgent(af.alarm);  /* ★ 急促只认 alarm 3/4 */
            bool adas_beep  = link && ((af.alarm != 0) || hard_brake);

            if (adas_beep) {
                if (!g_alarm_was) {              /* 刚开始: 记时刻 */
                    g_alarm_was = true;
                    g_alarm_tick = xTaskGetTickCount();
                } else if ((xTaskGetTickCount() - g_alarm_tick) >
                           pdMS_TO_TICKS(ALARM_BEEP_MAX_MS)) {
                    adas_beep = false;           /* 超时自动静音(灯仍联动) */
                }
            } else {
                g_alarm_was = false;
            }

            /* 急促档只由 alarm 3/4 决定; 激光距离保护仍走普通节奏 */
            beep_alert_ex(g_laser_hold || adas_beep, urgent);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ═══════════════════════════════════════════════════════════
 *  WS2812 车灯任务: 转向灯(第1~5 / 第11~15 黄闪) + 刹车灯(中间5颗红)
 *  (ws2812.h 中 WS2812_SELFTEST_ENABLE=1 时改用自检任务)
 * ═══════════════════════════════════════════════════════════ */

/* 转向灯闪烁半周期 ms: ADAS 规格要求 1.5Hz / 周期 666ms (亮 333ms) */
#define WS_TURN_BLINK_MS     333
#define WS_LIGHT_TASK_MS     20     /* 灯光刷新周期 ms (20ms 保证急刹闪烁/转向闪烁精度) */

#if !WS2812_SELFTEST_ENABLE
static void ws_light_task(void *pvParameters)
{
    (void)pvParameters;

    for (;;) {
        int8_t dir = 0;             /* -1=左转灯 +1=右转灯 0=无 */
        bool   brake = false;       /* 刹车灯 */

        adas_frame_t af;
        adas_get_frame(&af);
        bool adas_ok  = adas_link_ok();        /* 500ms 内有有效帧 */
        bool adas_eng = adas_link_engaged();   /* 曾被 ADAS 接管 */

        /* ── 看门狗超时: 规格要求所有灯熄灭 (独立运行时不受影响) ── */
        if (adas_eng && !adas_ok) {
            ws2812_set_brake(false);
            ws2812_set_turn(0, false);
            ws2812_show();
            vTaskDelay(pdMS_TO_TICKS(WS_LIGHT_TASK_MS));
            continue;
        }

        /* ── 转向灯: ADAS 命令优先(稳态位), 否则用本地变道阶段 ── */
        if (adas_ok && (af.light & 0x01u)) {
            dir = -1;                            /* b0 = 左转 */
        } else if (adas_ok && (af.light & 0x02u)) {
            dir = +1;                            /* b1 = 右转 */
        } else if (g_mode != APP_MODE_IDLE) {
            if (g_mode == APP_MODE_TASK1) {
                int ph1 = lf_task1_get_phase();
                /* Task1 = 右变道: 阶段1 右转 → 右灯; 阶段3 左转回正 → 左灯 */
                if (ph1 == 1)      dir = +1;
                else if (ph1 == 3) dir = -1;
            } else if (g_mode == APP_MODE_TASK2) {
                int ph2 = lf_task2_get_phase();
                /* Task2 = 左变道: 阶段1 左转 → 左灯; 阶段3 右转回正 → 右灯 */
                if (ph2 == 1)      dir = -1;
                else if (ph2 == 3) dir = +1;
            }
        }

        /* ── 刹车灯: ADAS b2(常亮) 或 本地刹车行为 ── */
        if (adas_ok && (af.light & 0x04u)) {
            brake = true;                        /* b2 = 刹车灯常亮 */
        }
        /* ADAS 模式: 减速/停车/急刹/闯红灯等待 等状态也点亮刹车灯 */
        if (adas_ok && (g_mode == APP_MODE_ADAS)) {
            switch (af.state) {
            case 0: case 2: case 3: case 9: case 10: case 11:
                brake = true;
                break;
            default:
                break;
            }
        }
        if (g_mode != APP_MODE_IDLE) {
            if (g_mode == APP_MODE_TASK1) {
                int ph1 = lf_task1_get_phase();
                if (ph1 == 5) brake = true;      /* 减速停车阶段 */
            } else if (g_mode == APP_MODE_TASK2) {
                int ph2 = lf_task2_get_phase();
                if (ph2 == 5) brake = true;
            } else if (g_mode == APP_MODE_TASK4) {
                if (lf_task4_is_deceleration() || lf_task4_is_done()) brake = true;
            } else if (g_mode == APP_MODE_TASK5) {
                if (g_stop_requested) brake = true;
            }
            /* 本地刹车行为: 全局停车请求(含超时/按键停止)、激光距离保护 */
            if (g_stop_requested || g_laser_hold) brake = true;
        }

        /* 闪烁节拍: 以 tick 计算, 保证节奏稳定 */
        bool blink_on = (((xTaskGetTickCount() / pdMS_TO_TICKS(WS_TURN_BLINK_MS)) & 1u) != 0u);

        /* ── ★ 刹车灯快速闪烁: 只认 alarm=3/4 (行人危险 / 前车危险) ──
         * 与急促蜂鸣共用 BEEP_URGENT_HALF_MS(60ms) 的 tick 网格 → 声光同步;
         * 与智驾使能无关(静态演示同样闪烁);
         * 说明 §3.4: "前车过近(贴脸点刹)" = state=10 + alarm=0 → 这里**不闪**,
         * 刹车灯仍按 light.b2 / state 常亮(普通档)。 */
        if (adas_ok && adas_alarm_is_urgent(af.alarm)) {
            brake = (((xTaskGetTickCount() /
                       pdMS_TO_TICKS(BEEP_URGENT_HALF_MS)) & 1u) != 0u);
        }

        ws2812_set_brake(brake);
        ws2812_set_turn(dir, blink_on);
        ws2812_show();

        vTaskDelay(pdMS_TO_TICKS(WS_LIGHT_TASK_MS));
    }
}
#endif  /* !WS2812_SELFTEST_ENABLE */

/* oled_task: 50ms 周期 — 纯渲染, 根据模式切换界面 */
static void oled_task(void *pvParameters)
{
    (void)pvParameters;
    char buf[16];
    TickType_t last_wake;

    OLED_Init();
    OLED_Clear();

    last_wake = xTaskGetTickCount();

    for (;;) {
        if (g_mode == APP_MODE_IDLE) {
            /* ── 菜单: 四行选择, 角标指示当前项 ── */
            OLED_ClearPageRange(0, 7);
            OLED_vsprint(0, 0,  16, g_menu_sel == 0 ? ">Task1" : " Task1");
            OLED_vsprint(0, 16, 16, g_menu_sel == 1 ? ">Task2" : " Task2");
            OLED_vsprint(0, 32, 16, g_menu_sel == 2 ? ">Task4" : " Task4");
            OLED_vsprint(0, 48, 16, g_menu_sel == 3 ? ">T5 Test" : " T5 Test");
            OLED_RefreshPartial(0, 7);
        } else if (g_mode == APP_MODE_ADAS) {
            /* ADAS 接管界面: 状态/灯控/链路/报警 */
            adas_frame_t af;
            adas_get_frame(&af);
            OLED_ClearPageRange(0, 5);
            OLED_vsprint(0, 0, 16, "ADAS");
            snprintf(buf, sizeof(buf), "ST:%u LK:%u",
                     (unsigned)af.state, adas_link_ok() ? 1u : 0u);
            OLED_vsprint(0, 16, 16, buf);
            snprintf(buf, sizeof(buf), "LT:%02X AL:%u",
                     (unsigned)af.light, (unsigned)af.alarm);
            OLED_vsprint(0, 32, 16, buf);
            OLED_RefreshPartial(0, 5);
        } else if (g_mode == APP_MODE_TASK1) {
            /* 第1行: 任务名, 第2行: 用时, 第3行: 阶段(右变道) */
            OLED_ClearPageRange(0, 5);
            OLED_vsprint(0, 0, 16, "Task1");
            uint32_t sec = g_task1_tenths / 10;
            uint8_t dec  = (uint8_t)(g_task1_tenths % 10);
            snprintf(buf, sizeof(buf), "%ld.%1u s", (long)sec, dec);
            OLED_vsprint(0, 16, 16, buf);
            OLED_vsprint(0, 32, 16, lf_task1_phase_str());
            OLED_RefreshPartial(0, 5);
        } else if (g_mode == APP_MODE_TASK2) {
            /* 第1行: 任务名, 第2行: 用时, 第3行: 变道阶段 */
            OLED_ClearPageRange(0, 5);
            OLED_vsprint(0, 0, 16, "Task2");
            uint32_t sec = g_task2_tenths / 10;
            uint8_t dec  = (uint8_t)(g_task2_tenths % 10);
            snprintf(buf, sizeof(buf), "%ld.%1u s", (long)sec, dec);
            OLED_vsprint(0, 16, 16, buf);
            OLED_vsprint(0, 32, 16, lf_task2_phase_str());
            OLED_RefreshPartial(0, 5);
        } else if (g_mode == APP_MODE_TASK4) {
            OLED_ClearPageRange(0, 3);
            OLED_vsprint(0, 0, 16, "Task4");
            uint32_t sec = g_task4_tenths / 10;
            uint8_t dec  = (uint8_t)(g_task4_tenths % 10);
            snprintf(buf, sizeof(buf), "%ld.%1u s", (long)sec, dec);
            OLED_vsprint(0, 16, 16, buf);
            OLED_RefreshPartial(0, 3);
        } else if (g_mode == APP_MODE_TASK5) {
            /* Task5 = 角度环测试: 起步→直行→变道→直行; 第二行显示计时, 第三行显示当前阶段 */
            OLED_ClearPageRange(0, 4);
            OLED_vsprint(0, 0, 16, "T5 Start->Lane");
            uint32_t sec = g_task5_tenths / 10;
            uint8_t dec  = (uint8_t)(g_task5_tenths % 10);
            snprintf(buf, sizeof(buf), "%ld.%1u s", (long)sec, dec);
            OLED_vsprint(0, 16, 16, buf);
            OLED_vsprint(0, 32, 16, lf_task5_phase_str());
            OLED_RefreshPartial(0, 4);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(50));
    }
}

/* ═══════════════════════════════════════════════════════════
 *  无线遥测/遥控 (不变)
 * ═══════════════════════════════════════════════════════════ */

static int32_t g_pid_kp = 80;
static int32_t g_pid_ki = 50;
static int32_t g_pid_kd = 0;

static void telem_task(void *pvParameters)
{
    (void)pvParameters;
    app_wheel_speed_t ws;
    char buf[160];
    for (;;) {
        app_tasks_get_wheel_speed(&ws);
        uint8_t g = gray_read();
        uint16_t dmm = 0xFFFF;                 /* 激光距离(mm), 无有效读数=0xFFFF */
        (void)laser_get_distance_mm(&dmm);

        /* ADAS 链路信息: state/light/alarm/flags + 链路/统计 */
        adas_frame_t af;
        adas_get_frame(&af);
        uint32_t fr, ce, to;
        adas_get_stats(&fr, &ce, &to);

        snprintf(buf, sizeof(buf),
                 "L:%ld R:%ld LT:%ld RT:%ld "
                 "KP:%ld KI:%ld KD:%ld M:%d G:%02X D:%u "
                 "AS:%u,%02X,%u,%02X LK:%u CE:%lu TO:%lu\r\n",
                 (long)ws.left_rpm, (long)-ws.right_rpm,
                 (long)ws.left_target_rpm, (long)-ws.right_target_rpm,
                 (long)g_pid_kp, (long)g_pid_ki, (long)g_pid_kd,
                 (int)g_mode, g, (unsigned)dmm,
                 (unsigned)af.state, (unsigned)af.light,
                 (unsigned)af.alarm, (unsigned)af.flags,
                 (unsigned)(adas_link_ok() ? 1 : 0),
                 (unsigned long)ce, (unsigned long)to);
        wireless_sendStr(buf);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void wireless_cmd_task(void *pvParameters)
{
    (void)pvParameters;
    char line[32];
    int  len = 0;
    for (;;) {
        while (wireless_available()) {
            char c = (char)wireless_read();
            if (c == '\r' || c == '\n') {
                if (len > 0) {
                    line[len] = '\0';
                    int32_t kp, ki, kd;
                    if (line[0] == 'C' && line[1] == '\0') {
                        /* 无线命令 C: 回读激光模块当前状态与距离 */
                        char lb[48];
                        uint16_t mm = 0;
                        bool ok = laser_get_distance_mm(&mm);
                        snprintf(lb, sizeof(lb), "LASER:%s %u mm State:%u\r\n",
                                 ok ? "OK" : "INVALID",
                                 ok ? (unsigned)mm : 0u,
                                 (unsigned)laser_get_state());
                        wireless_sendStr(lb);
                    } else if (sscanf(line, "K %d %d %d", &kp, &ki, &kd) == 3) {
                        g_pid_kp = kp; g_pid_ki = ki; g_pid_kd = kd;
                        speed_service_set_pid(kp, ki, kd);
                    }
                    len = 0;
                }
            } else if (len < (int)sizeof(line) - 1) {
                line[len++] = c;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ═══════════════════════════════════════════════════════════
 *  MPU6050 测试任务 —— 先确认陀螺仪硬件是否正常
 *    采样: PA7 Data-Ready 中断驱动(≈100Hz), 20ms 超时兜底
 *    打印: UART0 115200, 每 MPU_TEST_PRINT_MS 一行
 *    字段: WHO=0x68 正常 | INT=累计中断数(+本周期) | A(mg) 加速度
 *          G(0.1dps) 角速度 | T 温度 | YAW 陀螺Z积分(度, 仅示范)
 *    静止判据: A(mg)≈[0 0 1000], G≈[0 0 0], INT 每秒约 +100
 *    注意: 用整数定点打印(microlib 不支持 %f)
 * ═══════════════════════════════════════════════════════════ */

/* 把 "10 倍值" 打印成 xx.x (整数实现, 规避 microlib 无 %f) */
#if MPU_PRINT_ENABLE
static void fmt_tenths(char *dst, size_t n, int32_t v10)
{
    int32_t a = (v10 < 0) ? -v10 : v10;
    snprintf(dst, n, "%s%ld.%ld", (v10 < 0) ? "-" : "",
             (long)(a / 10), (long)(a % 10));
}
#endif

#if MPU_TASK_ENABLE
static void mpu_task(void *pvParameters)
{
    (void)pvParameters;
#if MPU_PRINT_ENABLE
    char           buf[224];
    char           ts[12];
    char           ys[12];
    uint32_t       err_cnt = 0u;
    uint32_t       last_int;
    TickType_t     last_print;
#endif
    mpu6050_data_t d = {0};
    uint32_t       i;
    float          gz_bias = 0.0f;
    TickType_t     t_last;

    vTaskDelay(pdMS_TO_TICKS(600));                 /* 等上电稳定 */

#if MPU_PRINT_ENABLE
    snprintf(buf, sizeof(buf), "MPU: WHO_AM_I=0x%02X %s\r\n",
             (unsigned)mpu6050_who_am_i(),
             mpu6050_is_ready() ? "(OK, 应为 0x68)"
                                : "(FAIL! 查 SDA=PA28 / SCL=PA31 / AD0 / 供电)");
    uart0_sendStr(buf);
#endif

    /* 静止零偏校准: 取 100 个样本(约 1s)求陀螺 Z 平均值 — 校准时车必须静止 */
    for (i = 0u; i < 100u; i++) {
        if (mpu6050_read(&d)) {
            gz_bias += d.gz;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    gz_bias /= 100.0f;
    mpu6050_set_gyro_bias(gz_bias);                 /* 供 yaw 积分(角度环)使用 */
    mpu6050_yaw_reset();                            /* 上电从 0 开始 */
    heading_hold_boot_capture();                    /* ★ 记下"上电时的角度" = ADAS 全程保持目标 */

#if MPU_PRINT_ENABLE
    fmt_tenths(ts, sizeof(ts), (int32_t)(gz_bias * 10.0f));
    snprintf(buf, sizeof(buf), "MPU: gyro-Z 零偏 = %s dps (静止校准完成)\r\n", ts);
    uart0_sendStr(buf);

    last_print = xTaskGetTickCount();
    last_int   = mpu6050_int_count();
#endif
    t_last = xTaskGetTickCount();

    for (;;) {
        TickType_t now;
        float      dt;

        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));   /* 等 Data-Ready */

        now    = xTaskGetTickCount();
        dt     = (float)((now - t_last) * portTICK_PERIOD_MS) * 0.001f;
        t_last = now;

        if (mpu6050_read(&d)) {
            mpu6050_yaw_update(dt);                 /* ★ yaw 积分: §4.10 角度环用 */
        }
#if MPU_PRINT_ENABLE
        else {
            err_cnt++;
        }

        if ((now - last_print) >= pdMS_TO_TICKS(MPU_PRINT_MS)) {
            uint32_t ic;
            last_print = now;
            ic = mpu6050_int_count();
            fmt_tenths(ts, sizeof(ts), (int32_t)(d.temp_c * 10.0f));
            fmt_tenths(ys, sizeof(ys), (int32_t)(mpu6050_get_yaw() * 10.0f));
            snprintf(buf, sizeof(buf),
                     "MPU: INT=%lu(+%lu) A(mg)=[%d %d %d] G(0.1dps)=[%d %d %d] T=%sC "
                     "YAW=%sdeg HOLDerr=%d(0.1deg) CORR=%d ERR=%lu\r\n",
                     (unsigned long)ic, (unsigned long)(ic - last_int),
                     (int)(d.ax * 1000.0f), (int)(d.ay * 1000.0f), (int)(d.az * 1000.0f),
                     (int)(d.gx * 10.0f), (int)(d.gy * 10.0f), (int)(d.gz * 10.0f),
                     ts, ys,
                     (int)(heading_hold_error_deg() * 10.0f),
                     (int)heading_hold_last_correction_rpm(),
                     (unsigned long)err_cnt);
            uart0_sendStr(buf);
            last_int = ic;
        }
#endif
    }
}
#endif /* MPU_TASK_ENABLE */

/* ═══════════════════════════════════════════════════════════
 *  任务创建
 * ═══════════════════════════════════════════════════════════ */

void app_tasks_start(void)
{
    if (!speed_service_init()) while (1) {}

    xTaskCreate(led_task,         "LED",      128, NULL, 1, NULL);
    xTaskCreate(speed_loop_task,  "SPD_LOOP", 512, NULL, 3, &g_speed_loop_task_handle);
    xTaskCreate(lf_task,          "LF",       512, NULL, 2, NULL);
    xTaskCreate(oled_task,        "OLED",     512, NULL, 1, NULL);
    wireless_init();
    xTaskCreate(telem_task,       "TELEM",    512, NULL, 1, NULL);
    xTaskCreate(wireless_cmd_task,"WCMD",     384, NULL, 1, NULL);
    laser_init();                                   /* 串口激光: UART3 PB2/PB3 */
    if (xTaskCreate(laser_task,   "LASER",    512, NULL, 1, NULL) != pdPASS) {
        uart0_sendStr("LASER task create FAILED (heap)\r\n");
    }
    beep_init();                                    /* 蜂鸣器: PB7 高电平触发 */
    xTaskCreate(beep_task,        "BEEP",     128, NULL, 1, NULL);
    ws2812_init();                                  /* WS2812B 灯带: PA14 SPI0+DMA */
    adas_link_init();                               /* ADAS 决策帧: UART1 RX=PB5 */
    mpu6050_init();                                 /* MPU6050: I2C0 PA28/PA31 + INT PA7 */
#if MPU_TASK_ENABLE
    xTaskCreate(mpu_task,         "MPU",     384, NULL, 2, &g_mpu_task_handle);
#endif
#if WS2812_SELFTEST_ENABLE
    xTaskCreate(ws2812_test_task, "WSTEST",   256, NULL, 1, NULL);
#else
    xTaskCreate(ws_light_task,    "WSLIGHT",  256, NULL, 1, NULL);
#endif

    vTaskStartScheduler();
    while (1) {}
}

/* ═══════════════════════════════════════════════════════════
 *  ISR 分发
 * ═══════════════════════════════════════════════════════════ */

void GROUP1_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (encoder_right_int_is_pending()) encoder_right_irq_handler();
    if (mpu6050_int_is_pending()) {                 /* MPU6050 Data-Ready (PA7) */
        mpu6050_int_handler();
        if (g_mpu_task_handle != NULL)
            vTaskNotifyGiveFromISR(g_mpu_task_handle, &xHigherPriorityTaskWoken);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void TIMER_0_INST_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    switch (DL_TimerG_getPendingInterrupt(TIMER_0_INST)) {
    case DL_TIMER_IIDX_ZERO:
        if (g_speed_loop_task_handle != NULL)
            vTaskNotifyGiveFromISR(g_speed_loop_task_handle, &xHigherPriorityTaskWoken);
        break;
    default: break;
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ═══════════════════════════════════════════════════════════
 *  FreeRTOS 钩子
 * ═══════════════════════════════════════════════════════════ */

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask; (void)pcTaskName;
    while (1) {}
}

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize)
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t uxIdleTaskStack[configMINIMAL_STACK_SIZE];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = uxIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
    StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t uxTimerTaskStack[configTIMER_TASK_STACK_DEPTH];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = uxTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}
