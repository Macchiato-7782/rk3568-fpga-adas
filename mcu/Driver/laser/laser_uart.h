/**
 * @file    laser_uart.h
 * @brief   串口版激光测距模块 (VL53L0X-UART 等) 驱动
 *
 * @details 模块以 ASCII 行输出, 形如:
 *              State;0 , Range Valid
 *              d:  224 mm
 *          驱动在 UART3 接收中断中收字节 → FreeRTOS 队列 → laser_task 解析,
 *          仅在 "Range Valid" 状态下发布 d 值(毫米), 供其它任务读取.
 *
 *          接线: 模块 TX → PB3 (UART3_RX)
 *                模块 RX → PB2 (UART3_TX, 本驱动不发命令, 可悬空)
 *                VCC → 3V3(VCC按模块要求)  GND → GND
 *          波特率: 115200 (syscfg UART_3 中可改)
 */

#ifndef LASER_UART_H
#define LASER_UART_H

#include <stdbool.h>
#include <stdint.h>

/** 初始化: 建接收队列 + 使能 UART3 RX 中断 (app_tasks_start 中调用) */
void laser_init(void);

/** FreeRTOS 任务入口: 解析模块数据流 */
void laser_task(void *pvParameters);

/** 获取最近一次有效距离(mm); 返回 false 表示当前无有效读数(Invalid/超时) */
bool laser_get_distance_mm(uint16_t *mm);

/** 最近一次的 State 数值 (模块 State;n 中的 n; 0=正常) */
uint8_t laser_get_state(void);

/** 是否曾成功解析过数据 (用于区分"没接线"和"数据无效") */
bool laser_is_streaming(void);

#endif /* LASER_UART_H */
