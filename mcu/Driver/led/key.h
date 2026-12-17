/**
 * @file    key.h
 * @brief   双按键检测模块接口 (PA18/PB14, 软件消抖)
 * @note    原 PA12 用户按键已取消: PA12 改作 SPI0_SCLK 供 WS2812 灯带使用
 */
#ifndef KEY_H
#define KEY_H

#include <stdbool.h>

/** @brief 初始化所有按键消抖模块 */
void key_init(void);

/**
 * @brief  按钮一 (PA18) — 启动任务
 * @return true=按下, false=释放
 */
bool key_read_btn1(void);

/**
 * @brief  按钮二 (PB14) — 执行/返回菜单
 * @return true=按下, false=释放
 */
bool key_read_btn2(void);

#endif /* KEY_H */
