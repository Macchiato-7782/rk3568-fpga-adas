/**
 * @file    ws2812.h
 * @brief   WS2812B 灯带驱动 (SPI0 + DMA, 数据脚 PA14)
 *
 * @details 依据规格书实现:
 *           每 bit 周期 1.25µs (800kbps): 0 码 = 0.4µs 高 + 0.85µs 低
 *                                          1 码 = 0.8µs 高 + 0.45µs 低
 *           颜色顺序 GRB, 高位先发; 发完保持低电平 ≥50µs 锁存(本驱动用 1ms).
 *
 *           实现方式: 3bit 编码 + SPI0 硬件时序
 *             数据位 0 → SPI 位 100b,  数据位 1 → SPI 位 110b
 *             SPI 2.5MHz → 每 SPI 位 0.4µs, 恰好复现规格书的 T0H/T1H/T0L/T1L
 *           好处: 时序由硬件保证, 无需关中断、无需微调, 不影响串口/控制任务.
 *
 * @note    接线: PA14(SPI0_MOSI) → [电平转换] → 330Ω → 灯带 DIN
 *          供电: 灯带 5V 独立供电 + 1000µF, 必须与 MCU 共地.
 *          (SCLK=PA12/MISO=PA13 由 SPI 外设占用但不接线)
 */

#ifndef WS2812_H
#define WS2812_H

#include <stdint.h>
#include <stdbool.h>

/** 灯珠数量 (按实际灯带改; 当前: 15 颗) */
#define WS2812_NUM_LEDS   15

/* 自检模式 (排查"某几颗颜色不对"):
 *   0 = 正常车灯逻辑 (转向+刹车)
 *   1 = 全通道自检: ① 全红→全绿→全蓝→全黄 (查三通道)
 *                   ② 逐颗点亮黄色, 串口打印灯序号 (查灯序/单颗异常)
 *   2 = 只点亮"第5颗 + 第15颗"(黄色, 1s 亮/1s 灭), 隔离测试这两颗
 * 定位完记得改回 0 */
#define WS2812_SELFTEST_ENABLE   0

/** 初始化 (app_tasks_start 中调用; 拉低数据线) */
void ws2812_init(void);

/** 设置第 idx 颗灯颜色 (0~255, 顺序 R,G,B; 内部按 GRB 发送) */
void ws2812_set(uint16_t idx, uint8_t r, uint8_t g, uint8_t b);

/** 全部灯设成同一颜色 */
void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b);

/** 全部熄灭(仅改缓冲, 需调用 ws2812_show 生效) */
void ws2812_clear(void);

/** 把缓冲区发送到灯带 (任务上下文调用; 内含 1ms 锁存延时) */
void ws2812_show(void);

/* ═══════════════ 车用语义层 (转向灯 / 刹车灯) ═══════════════
 * 灯位约定 (15 颗):
 *   第1~5  颗(idx 0~4)  = 左转向灯
 *   第6~10 颗(idx 5~9)  = 刹车灯 (中间 5 颗)
 *   第11~15颗(idx 10~14)= 右转向灯
 * 这两函数只改缓冲区, 修改后需调用 ws2812_show() 才会显示.
 */

/** 刹车灯: true=中间5颗常亮红, false=灭 */
void ws2812_set_brake(bool on);

/** 转向灯: dir = -1 左 / +1 右 / 0 两侧灭; on = 该周期是否点亮(用于闪烁) */
void ws2812_set_turn(int8_t dir, bool on);

/** 测试任务入口: 红→绿→蓝→灭 循环, 用于验证接线与时序 */
void ws2812_test_task(void *pvParameters);

#endif /* WS2812_H */
