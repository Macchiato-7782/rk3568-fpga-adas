/**
 * @file    gray.h
 * @brief   八路灰度循迹传感器驱动
 *   CH1=PB17 CH2=PB25 CH3=PA25 CH4=PA27
 *   CH5=PB24 CH6=PA22 CH7=PA15 CH8=PB18
 *   返回 0=黑线, 1=白底 (取反后), 位7=CH8 ... 位0=CH1
 *
 * @note    2026-09-30: 该传感器**未接线、不使用**, main.syscfg 中已停用
 *          GPIO_GRAY_SENSOR(上述 8 个脚已腾出)。此时 gray_read() 恒返回 0xFF
 *          (全白底), 与"配了内部上拉但没插传感器"的实际读数一致 → 上层行为不变。
 *          恢复: 还原 main.syscfg 的 GPIO_GRAY_SENSOR 块并重新生成, 代码无需改。
 */

#ifndef GRAY_H
#define GRAY_H

#include <stdint.h>

/** 读取八路灰度，1=黑线 0=白底，bit7=CH8 ... bit0=CH1 */
uint8_t gray_read(void);

/** 获取指定通道（1~8），1=黑线 */
uint8_t gray_get_ch(uint8_t ch);

/** 打印到串口（需先初始化 UART） */
void gray_print(void);

#endif
