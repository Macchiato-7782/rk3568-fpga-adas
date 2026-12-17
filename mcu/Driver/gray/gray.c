/**
 * @file    gray.c
 * @brief   八路灰度循迹传感器驱动 (SysConfig 管理引脚)
 */

#include "gray/gray.h"
#include "ti_msp_dl_config.h"
#include "UART/uart0.h"
#include <stdio.h>

/* 通道定义来自 SysConfig 的 GPIO_GRAY_SENSOR
 *
 * 2026-09-30: 灰度传感器未接线、不使用 → main.syscfg 中已停用 GPIO_GRAY_SENSOR
 * (腾出 PB17/PB25/PA25/PA27/PB24/PA22/PA15/PB18)。这里用"生成宏是否存在"兜底:
 * 没有配置引脚时 gray_read() 恒返回 0xFF = "全部白底" —— 与"引脚配了内部上拉、
 * 但没插传感器"时的实际读数完全一致, 因此停用灰度**不改变上层行为**
 * (Task5 循迹仍走丢线恢复分支, 遥测 G: 字段仍为 FF)。
 *
 * 恢复灰度: 在 main.syscfg 中还原 GPIO_GRAY_SENSOR 块并重新生成 SysConfig,
 * 本文件无需任何改动。 */

#if defined(GPIO_GRAY_SENSOR_CH1_PIN)

uint8_t gray_read(void)
{
    uint8_t v = 0;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH1_PORT,
                           GPIO_GRAY_SENSOR_CH1_PIN))) v |= 0x01;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH2_PORT,
                           GPIO_GRAY_SENSOR_CH2_PIN))) v |= 0x02;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH3_PORT,
                           GPIO_GRAY_SENSOR_CH3_PIN))) v |= 0x04;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH4_PORT,
                           GPIO_GRAY_SENSOR_CH4_PIN))) v |= 0x08;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH5_PORT,
                           GPIO_GRAY_SENSOR_CH5_PIN))) v |= 0x10;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH6_PORT,
                           GPIO_GRAY_SENSOR_CH6_PIN))) v |= 0x20;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH7_PORT,
                           GPIO_GRAY_SENSOR_CH7_PIN))) v |= 0x40;
    if (!(DL_GPIO_readPins(GPIO_GRAY_SENSOR_CH8_PORT,
                           GPIO_GRAY_SENSOR_CH8_PIN))) v |= 0x80;
    return ~v;  /* 取反: 白=1 黑=0 */
}

#else   /* 灰度未配置 (未接线 / 不使用) */

uint8_t gray_read(void)
{
    return 0xFF;    /* 恒定"全白": 上层照常走丢线/无目标分支 */
}

#endif  /* GPIO_GRAY_SENSOR_CH1_PIN */

uint8_t gray_get_ch(uint8_t ch)
{
    if (ch < 1 || ch > 8) return 0;
    return (gray_read() >> (ch - 1)) & 0x01;
}

void gray_print(void)
{
    uint8_t s = gray_read();
    char b[12];
    snprintf(b, sizeof(b), "%d%d%d%d%d%d%d%d\r\n",
        (s>>7)&1,(s>>6)&1,(s>>5)&1,(s>>4)&1,
        (s>>3)&1,(s>>2)&1,(s>>1)&1,(s>>0)&1);
    uart0_sendStr(b);
}
