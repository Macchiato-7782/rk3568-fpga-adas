/**
 * @file    adas_link.h
 * @brief   ADAS(上位机 RK3568) → 小车控制板 决策帧链路
 *
 * @details 依据《ADAS串口帧说明 v1.1》实现:
 *           串口: UART1, PB5=RX(接主机TX), PB4=TX(回传未用), 115200 8N1
 *           帧  : 12 字节  AA 55 | SEQ CMD LEN | state arrow light alarm lane flags | CRC8
 *                 CRC8 多项式 0x07 / 初值 0x00, 覆盖 byte[2..10]
 *           节奏: 主机 50Hz 心跳(20ms); 任一字段变化立即补发
 *           看门狗: 超过 500ms 未收到有效帧 → 认为链路失效(调用方: 停车+灯灭)
 *
 * @note    默认"独立模式": 从未收到过有效帧时, 本模块不影响小车原有行为;
 *          一旦收到过帧(g_ever_valid), 就进入"ADAS 接管"状态:
 *            flags.b0=1 → 允许行驶;  b0=0 → 电机必须停(只联动灯);
 *            500ms 无帧 → 停车 + 灯全灭.
 */

#ifndef ADAS_LINK_H
#define ADAS_LINK_H

#include <stdbool.h>
#include <stdint.h>

#define ADAS_FRAME_LEN        12u   /* 固定帧长 */
#define ADAS_TIMEOUT_MS       500u  /* 看门狗超时 ms (规格要求) */

/* ── 内置决策帧模拟器 (台架自测, 无需 RK3568) ──
 *   1 = 使能: adas_poll() 每 20ms 通过"真实解析路径"注入一帧, 按序演示:
 *         直行 → 左变道 → 直行 → 右变道 → 直行 → 红灯停 → 直行
 *         → 行人急刹(急促鸣叫) → 直行 → 只亮灯(不使能) → 静默(触发500ms看门狗)
 *       循环执行; UART0 会打印当前模拟阶段名.
 *   0 = 正常: 只从 UART1(PB5) 接收真实主机的帧.
 *   ⚠ 台架测完务必改回 0, 否则会与真实主机数据混在一起. */
#define ADAS_SIM_ENABLE       0

/** 决策帧字段 (最近一帧有效数据) */
typedef struct {
    uint8_t seq;      /**< 序号 0~255 */
    uint8_t state;    /**< 状态机状态, 见规格 §3.1 */
    uint8_t arrow;    /**< 行为箭头: 0无 1左 2直行 3右 */
    uint8_t light;    /**< 灯控位: b0左转 b1右转 b2刹车 (稳态, 闪烁由M0产生) */
    uint8_t alarm;    /**< 报警: 0无 1闯红灯 2实线变道 3行人 4前车 5侧方 */
    uint8_t lane;     /**< 自车车道: 1左 2中 3右 */
    uint8_t flags;    /**< b0=智驾使能, b1~b7 预留 */
} adas_frame_t;

/** 初始化: 使能 UART1 RX 中断 (在 app_tasks_start 中调用) */
void adas_link_init(void);

/** 20ms 周期调用: 维护看门狗状态 (link_ok / timeouts) */
void adas_poll(void);

/** 取最近一帧快照 (含 valid 标志) */
void adas_get_frame(adas_frame_t *out);

/** 500ms 内收到过有效帧 */
bool adas_link_ok(void);

/** 是否曾被 ADAS 接管过(收到过至少一帧有效帧); 用于区分"独立运行" */
bool adas_link_engaged(void);

/** 是否允许行驶: 链路正常 且 flags.b0=1 */
bool adas_driving_enabled(void);

/** 看门狗已超时 (被接管过 且 当前链路失效) */
bool adas_watchdog_timeout(void);

/** 统计: 有效帧数 / CRC 错误数 / 看门狗超时次数 */
void adas_get_stats(uint32_t *frames, uint32_t *crc_errs, uint32_t *timeouts);

#endif /* ADAS_LINK_H */
