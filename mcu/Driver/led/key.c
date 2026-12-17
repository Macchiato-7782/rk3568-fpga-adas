/**
 * @file    key.c
 * @brief   双按键检测模块 (PA18/PB14, 软件消抖)
 * @note
 *   消抖: 连续两次读到相同电平才确认状态变化
 *   按键: 一端接 GND, 另一端接 GPIO, 内部上拉, 按下=低电平=true
 *   注: 原 PA12"用户按键"已取消 —— PA12 改作 SPI0_SCLK 供 WS2812 灯带使用
 *       (该按键功能从未被调用), 详见 Driver/ws2812/ws2812.h
 */
#include "key.h"
#include "ti_msp_dl_config.h"

/* ── 按钮一 (PA18) ── */
#define BTN1_PORT  GPIO_BTN1_PORT
#define BTN1_PIN   GPIO_BTN1_PIN_BTN1_PIN

/* ── 按钮二 (PB14) ── */
#define BTN2_PORT  GPIO_BTN2_PORT
#define BTN2_PIN   GPIO_BTN2_PIN_BTN2_PIN

/* ── 消抖状态 ── */
static bool btn1_last_raw  = false;
static bool btn1_debounced = false;

static bool btn2_last_raw  = false;
static bool btn2_debounced = false;

void key_init(void)
{
    btn1_last_raw  = false;
    btn1_debounced = false;
    btn2_last_raw  = false;
    btn2_debounced = false;
}

bool key_read_btn1(void)
{
    bool raw = (DL_GPIO_readPins(BTN1_PORT, BTN1_PIN) == 0);
    if (raw == btn1_last_raw) {
        btn1_debounced = raw;
    }
    btn1_last_raw = raw;
    return btn1_debounced;
}

bool key_read_btn2(void)
{
    bool raw = (DL_GPIO_readPins(BTN2_PORT, BTN2_PIN) == 0);
    if (raw == btn2_last_raw) {
        btn2_debounced = raw;
    }
    btn2_last_raw = raw;
    return btn2_debounced;
}
