/**
 * @file    beep.c  蜂鸣器驱动实现 (PB7, 高电平触发)
 *
 * @brief   三种鸣叫来源:
 *           1) 上电自检: 短鸣一声 (BEEP_STARTUP_BEEP=1)
 *           2) 报警模式: beep_alert(true) 后间断鸣叫, 直到 beep_alert(false)
 *              —— 供"激光测距到 200mm 停车"等事件使用
 *           3) 持续测试: BEEP_TEST_ENABLE=1 时"响-停"循环 (调试接线用)
 */

#include "beep.h"
#include "ti_msp_dl_config.h"

#include "FreeRTOS.h"
#include "task.h"

/* ═══════════════ 可调参数 ═══════════════ */
#define BEEP_STARTUP_BEEP    1      /* 1=上电自检短鸣一声 0=不鸣 */
#define BEEP_TEST_ENABLE     0      /* 1=持续测试鸣叫(接线调试用) 0=关闭 */
#define BEEP_TEST_ON_MS      500    /* 测试: 响的时长 ms */
#define BEEP_TEST_OFF_MS     500    /* 测试: 停的时长 ms */

#define BEEP_ALERT_ON_MS     120    /* 普通报警: 每次鸣叫时长 ms     调大=更响更长 */
#define BEEP_ALERT_OFF_MS    280    /* 普通报警: 两次鸣叫间隔 ms     调小=更急促 */
/* 急促(急刹)节奏 = BEEP_URGENT_HALF_MS(beep.h, 60ms) 的 tick 网格,
 * 与急刹刹车灯闪烁共用, 保证声光同步 */
#define BEEP_IDLE_POLL_MS    50     /* 无动作时的轮询周期 ms */

#define BEEP_PORT   GPIO_BEEP_PORT
#define BEEP_PIN    GPIO_BEEP_PIN_BEEP_PIN

static volatile bool g_alert = false;
static volatile bool g_urgent = false;

void beep_init(void)
{
    beep_off();                     /* PB7 拉低, 上电默认静音 */
    g_alert = false;
    g_urgent = false;
}

void beep_on(void)
{
    DL_GPIO_setPins(BEEP_PORT, BEEP_PIN);
}

void beep_off(void)
{
    DL_GPIO_clearPins(BEEP_PORT, BEEP_PIN);
}

void beep_toggle(void)
{
    DL_GPIO_togglePins(BEEP_PORT, BEEP_PIN);
}

void beep_pulse_ms(uint32_t ms)
{
    beep_on();
    vTaskDelay(pdMS_TO_TICKS(ms));
    beep_off();
}

void beep_alert(bool enable)
{
    g_alert = enable;
    if (!enable) {
        beep_off();                 /* 立即静音 */
    }
}

void beep_alert_ex(bool enable, bool urgent)
{
    g_urgent = urgent;
    beep_alert(enable);
}

bool beep_is_alerting(void)
{
    return g_alert;
}

void beep_task(void *pvParameters)
{
    (void)pvParameters;

    vTaskDelay(pdMS_TO_TICKS(1500));   /* 等其它模块初始化完成 */

#if BEEP_STARTUP_BEEP
    beep_pulse_ms(120);                /* 自检: 短鸣一声 = 程序在跑 */
    vTaskDelay(pdMS_TO_TICKS(200));
#endif

    for (;;) {
        if (g_alert && g_urgent) {
            /* 急促档(急刹): 用 tick 网格产生 响60/灭60, 与刹车灯闪烁同网格 */
            bool on = ((xTaskGetTickCount() /
                        pdMS_TO_TICKS(BEEP_URGENT_HALF_MS)) & 1u) != 0u;
            if (on) {
                beep_on();
            } else {
                beep_off();
            }
            vTaskDelay(pdMS_TO_TICKS(20));      /* 20ms 采样, 与灯光任务同节拍 */
        } else if (g_alert) {
            /* 普通报警: 间断鸣叫 */
            beep_on();
            vTaskDelay(pdMS_TO_TICKS(BEEP_ALERT_ON_MS));
            beep_off();
            vTaskDelay(pdMS_TO_TICKS(BEEP_ALERT_OFF_MS));
        } else if (BEEP_TEST_ENABLE) {
            beep_on();
            vTaskDelay(pdMS_TO_TICKS(BEEP_TEST_ON_MS));
            beep_off();
            vTaskDelay(pdMS_TO_TICKS(BEEP_TEST_OFF_MS));
        } else {
            beep_off();
            vTaskDelay(pdMS_TO_TICKS(BEEP_IDLE_POLL_MS));
        }
    }
}
