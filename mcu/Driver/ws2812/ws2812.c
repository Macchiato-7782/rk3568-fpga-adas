/**
 * @file    ws2812.c  WS2812B 灯带驱动实现 (SPI0 + DMA, 硬件时序)
 *
 * @brief   3bit 编码法: 每个数据位用 3 个 SPI 位表示
 *             数据位 0 → SPI 位 100b
 *             数据位 1 → SPI 位 110b
 *          SPI 时钟 = 80MHz/((1+15)*2) = 2.5MHz → 每 SPI 位 0.4µs, 于是:
 *             0 码 T0H=0.4µs (规格 0.4±0.15) ✓  T0L=0.8µs (0.85±0.15) ✓
 *             1 码 T1H=0.8µs (0.8±0.15)  ✓  T1L=0.4µs (0.45±0.15) ✓
 *          时序完全由 SPI 硬件产生: 不需关中断、不需软件微调、不影响串口。
 *
 * @note    颜色顺序 GRB, 高位先发; 每字节编码后恰好以 0 结尾,
 *          所以发完 MOSI 自然停在低电平, 再用 1ms 延时完成锁存(≥50µs)。
 *          15 颗灯 = 1080 SPI 位 = 135 字节, 2.5MHz 下约 432µs 发完。
 */

#include "ws2812.h"
#include "ti_msp_dl_config.h"
#include "UART/uart0.h"

#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>

/* ═══════════════ 可调参数 ═══════════════ */
#define WS2812_TEST_ENABLE   0    /* 1=上电跑"红绿蓝灭"测试灯效(调试用) 0=关闭 */
#define WS2812_TEST_BRIGHT   32     /* 测试亮度 0~255 (先低亮度, 省电/护眼) */
#define WS2812_TEST_STEP_MS  700    /* 测试换色周期 ms */

/* ── 车用灯效参数 ── */
#define WS_BRAKE_R           48     /* 刹车灯红光亮度 0~255  调大=更亮 */
#define WS_BRAKE_G           0
#define WS_BRAKE_B           0
#define WS_TURN_R            48     /* 转向灯黄色 = 红+绿      调大=更亮/更偏橙 */
#define WS_TURN_G            28
#define WS_TURN_B            0
#define WS_TURN_BLINK_MS     300    /* 转向灯闪烁半周期 ms: 300=亮300/灭300(约1.7Hz) */
#define WS_TURN_SWAP_LR      0      /* 灯带装反(左右颠倒)时改 1 */
#define WS_CAR_TASK_MS       60     /* 车灯刷新周期 ms (闪烁节拍由此细分) */

#define WS_TX_BYTES   (WS2812_NUM_LEDS * 9u)   /* 每颗 24bit × 3 = 9 字节 */

typedef struct {
    uint8_t r, g, b;
} ws_rgb_t;

static ws_rgb_t g_led[WS2812_NUM_LEDS];
static uint8_t  g_tx[WS_TX_BYTES];

/* 把一个颜色字节展开成 3 个 SPI 字节 (3bit/位编码, 高位先发) */
static void ws_encode_byte(uint8_t v, uint8_t *out)
{
    uint32_t acc = 0;
    for (int8_t i = 7; i >= 0; i--) {
        acc = (acc << 3) | ((v & (1u << i)) ? 0x6u : 0x4u);   /* 1→110b, 0→100b */
    }
    out[0] = (uint8_t)(acc >> 16);
    out[1] = (uint8_t)(acc >> 8);
    out[2] = (uint8_t)acc;
}

void ws2812_init(void)
{
    ws2812_clear();
}

void ws2812_set(uint16_t idx, uint8_t r, uint8_t g, uint8_t b)
{
    if (idx >= WS2812_NUM_LEDS) return;
    g_led[idx].r = r;
    g_led[idx].g = g;
    g_led[idx].b = b;
}

void ws2812_set_all(uint8_t r, uint8_t g, uint8_t b)
{
    for (uint16_t i = 0; i < WS2812_NUM_LEDS; i++) {
        ws2812_set(i, r, g, b);
    }
}

void ws2812_clear(void)
{
    ws2812_set_all(0, 0, 0);
}

/* ── 车用语义层 ── */

/* 灯位索引 (0 基, 共 15 颗):
 *   左转向 = 第1~5颗  → idx 0~4
 *   刹车灯 = 第6~10颗 → idx 5~9  (中间 5 颗)
 *   右转向 = 第11~15颗→ idx 10~14
 */
#define WS_IDX_TURN_L_F  0
#define WS_IDX_TURN_L_L  4
#define WS_IDX_BRAKE_F   5
#define WS_IDX_BRAKE_L   9
#define WS_IDX_TURN_R_F  10
#define WS_IDX_TURN_R_L  14

void ws2812_set_brake(bool on)
{
    uint8_t r = on ? WS_BRAKE_R : 0;
    uint8_t g = on ? WS_BRAKE_G : 0;
    uint8_t b = on ? WS_BRAKE_B : 0;
    for (uint8_t i = WS_IDX_BRAKE_F; i <= WS_IDX_BRAKE_L; i++) {
        ws2812_set(i, r, g, b);
    }
}

void ws2812_set_turn(int8_t dir, bool on)
{
#if WS_TURN_SWAP_LR
    dir = (int8_t)(-dir);
#endif
    uint8_t r = on ? WS_TURN_R : 0;
    uint8_t g = on ? WS_TURN_G : 0;
    uint8_t b = on ? WS_TURN_B : 0;

    /* 左转向灯 (第1~5颗): dir<0 且点亮时亮黄, 否则灭 */
    uint8_t lr = (dir < 0) ? r : 0;
    uint8_t lg = (dir < 0) ? g : 0;
    uint8_t lb = (dir < 0) ? b : 0;
    for (uint8_t i = WS_IDX_TURN_L_F; i <= WS_IDX_TURN_L_L; i++) {
        ws2812_set(i, lr, lg, lb);
    }

    /* 右转向灯 (第11~15颗) */
    uint8_t rr = (dir > 0) ? r : 0;
    uint8_t rg = (dir > 0) ? g : 0;
    uint8_t rb = (dir > 0) ? b : 0;
    for (uint8_t i = WS_IDX_TURN_R_F; i <= WS_IDX_TURN_R_L; i++) {
        ws2812_set(i, rr, rg, rb);
    }
}

void ws2812_show(void)
{
    uint8_t *p = g_tx;

    /* 1) 编码: 按 GRB 顺序展开成 SPI 位流 */
    for (uint16_t i = 0; i < WS2812_NUM_LEDS; i++) {
        ws_encode_byte(g_led[i].g, p); p += 3;
        ws_encode_byte(g_led[i].r, p); p += 3;
        ws_encode_byte(g_led[i].b, p); p += 3;
    }

    /* 2) DMA 从缓冲区搬到 SPI TX FIFO */
    DL_DMA_disableChannel(DMA, DMA_WS_CHAN_ID);
    DL_DMA_setSrcAddr(DMA, DMA_WS_CHAN_ID, (uint32_t)&g_tx[0]);
    DL_DMA_setDestAddr(DMA, DMA_WS_CHAN_ID, (uint32_t)(&SPI_WS_INST->TXDATA));
    DL_DMA_setTransferSize(DMA, DMA_WS_CHAN_ID, WS_TX_BYTES);
    DL_DMA_enableChannel(DMA, DMA_WS_CHAN_ID);

    /* 3) 等 DMA 推完 + SPI 移完 (硬件时序, 中断保持开启) */
    uint32_t guard = 400000u;
    while (DL_DMA_getTransferSize(DMA, DMA_WS_CHAN_ID) != 0u && guard) {
        guard--;
    }
    guard = 400000u;
    while (!DL_SPI_isTXFIFOEmpty(SPI_WS_INST) && guard) {
        guard--;
    }
    guard = 400000u;
    while (DL_SPI_isBusy(SPI_WS_INST) && guard) {
        guard--;
    }

    /* 4) 锁存: 数据线已为低, 保持 ≥50µs (这里 1ms) */
    vTaskDelay(pdMS_TO_TICKS(1));
}

void ws2812_test_task(void *pvParameters)
{
    (void)pvParameters;

#if WS2812_SELFTEST_ENABLE == 2
    /* 模式2: 只点亮第5颗(idx4) 与 第15颗(idx14), 黄色 1s 亮/1s 灭
     * 用于隔离判断: 单独驱动这两颗时颜色是否正常 */
    vTaskDelay(pdMS_TO_TICKS(1200));
    for (;;) {
        ws2812_clear();
        ws2812_set(4,  40, 40, 0);      /* 第5颗  黄 */
        ws2812_set(14, 40, 40, 0);      /* 第15颗 黄 */
        ws2812_show();
        uart0_sendStr("WS: LED 5 & 15 = YELLOW (40,40,0)\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
        ws2812_clear();
        ws2812_show();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif WS2812_SELFTEST_ENABLE == 1
    char buf[40];
    vTaskDelay(pdMS_TO_TICKS(1200));    /* 等上电稳定 */

    for (;;) {
        /* ① 三通道测试: 逐色全亮, 用于判断某通道(绿/蓝)是否偏弱 */
        ws2812_set_all(40, 0, 0);   ws2812_show();
        uart0_sendStr("WS: all RED\r\n");    vTaskDelay(pdMS_TO_TICKS(1000));
        ws2812_set_all(0, 40, 0);   ws2812_show();
        uart0_sendStr("WS: all GREEN\r\n");  vTaskDelay(pdMS_TO_TICKS(1000));
        ws2812_set_all(0, 0, 40);   ws2812_show();
        uart0_sendStr("WS: all BLUE\r\n");   vTaskDelay(pdMS_TO_TICKS(1000));
        ws2812_set_all(40, 40, 0);  ws2812_show();
        uart0_sendStr("WS: all YELLOW\r\n"); vTaskDelay(pdMS_TO_TICKS(1000));
        ws2812_clear();             ws2812_show();
        vTaskDelay(pdMS_TO_TICKS(500));

        /* ② 单灯逐个点亮(黄): 串口同步打印灯序号
         *    若某颗单独点亮时颜色就不对 → 灯珠/供电问题
         *    若单独点亮正常、成组时不对 → 数据完整性/供电跌落问题 */
        for (uint16_t i = 0; i < WS2812_NUM_LEDS; i++) {
            ws2812_clear();
            ws2812_set(i, 40, 40, 0);
            ws2812_show();
            snprintf(buf, sizeof(buf), "WS: LED %u (idx %u)\r\n",
                     (unsigned)(i + 1u), (unsigned)i);
            uart0_sendStr(buf);
            vTaskDelay(pdMS_TO_TICKS(300));
        }
        ws2812_clear(); ws2812_show();
        uart0_sendStr("WS: selftest loop done\r\n");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
#elif WS2812_TEST_ENABLE
    vTaskDelay(pdMS_TO_TICKS(1200));    /* 等上电稳定 */

    for (;;) {
        ws2812_set_all(WS2812_TEST_BRIGHT, 0, 0);              /* 红 */
        ws2812_show();
        vTaskDelay(pdMS_TO_TICKS(WS2812_TEST_STEP_MS));

        ws2812_set_all(0, WS2812_TEST_BRIGHT, 0);              /* 绿 */
        ws2812_show();
        vTaskDelay(pdMS_TO_TICKS(WS2812_TEST_STEP_MS));

        ws2812_set_all(0, 0, WS2812_TEST_BRIGHT);              /* 蓝 */
        ws2812_show();
        vTaskDelay(pdMS_TO_TICKS(WS2812_TEST_STEP_MS));

        ws2812_set_all(0, 0, 0);                               /* 灭 */
        ws2812_show();
        vTaskDelay(pdMS_TO_TICKS(WS2812_TEST_STEP_MS));
    }
#else
    vTaskDelete(NULL);
#endif
}
