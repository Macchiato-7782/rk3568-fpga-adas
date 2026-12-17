/**
 * @file    laser_uart.c  串口版激光测距模块驱动实现
 *
 * @brief   数据格式(模块自动输出):
 *              State;0 , Range Valid   \r\n
 *              d:  224 mm              \r\n
 *          "Range Valid" 表示本帧有效; d: 后为毫米值.
 *          解析策略:
 *           - 收到含 "Valid" 的行 → 有效标志置位; 含 "Invalid" → 清零
 *           - 收到 "d:" 行 → 解析数值, 若有效标志置位则发布为当前距离
 *           - 超过 LASER_STALE_MS 无新数据 → 视为无效(避免用旧值做控制)
 *         取数失败/未接线时, 每 ~2s 打印一次诊断提示(UART0).
 */

#include "laser_uart.h"
#include "ti_msp_dl_config.h"
#include "UART/uart0.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* ═══════════════ 可调参数 ═══════════════ */
#define LASER_RAW_PRINT_ENABLE   1   /* 1=把模块原始数据行打印到 UART0(调试用) 0=关闭 */
#define LASER_RAW_PRINT_EVERY_N  1   /* 每 N 行打印一行: 1=全部打印 2=隔一行 */
#define LASER_RX_QUEUE_LEN   128    /* 接收字节队列长度 */
#define LASER_LINE_MAX       64     /* 单行最大长度 */
#define LASER_STALE_MS       600    /* 超过该时间无新 d 值则判为无效 */

/* 有效量程窗口: 越界哨兵值(0 / 8190 / 8191 等)与超量程读数一律视为无效,
 * 避免"越界帧 d=0"被误判成 0mm 贴近而触发停车.
 *   调小 MIN=允许更近距离才算有效   调大 MAX=允许更远距离才算有效 */
#define LASER_MIN_VALID_MM   30
#define LASER_MAX_VALID_MM   4000

#define LASER_OOR_PRINT      1      /* 1=越界/无效读数时每2s打印一次提示 */
#define LASER_DIAG_MS        2000   /* 无数据诊断打印周期 */
#define LASER_TASK_STACK     512
#define LASER_TASK_PRIO      1

/* ═══════════════ 内部状态 ═══════════════ */
static QueueHandle_t g_rxq = NULL;

static volatile bool     g_valid = false;      /* 最近一帧 Range Valid */
static volatile bool     g_have  = false;      /* 已发布过有效距离 */
static volatile uint16_t g_mm = 0;             /* 最近距离(mm) */
static volatile uint8_t  g_state = 0xFF;       /* State;n */
static volatile bool     g_streaming = false;  /* 曾收到过完整行 */
static volatile TickType_t g_last_tick = 0;    /* 最近一次发布距离时刻 */

/* ═══════════════ 行解析 ═══════════════ */
static void laser_parse_line(char *line)
{
    char *p;
    g_streaming = true;

    /* ── 状态行: State;n , Range Valid / Invalid 等 ──
     * 策略: 只要出现 "State;"(状态行) 就重新判定有效标志,
     *       判定不出明确的 Valid 一律按无效处理(保守),
     *       避免沿用上一帧的"有效"状态导致越界帧被误用. */
    if ((p = strstr(line, "State;")) != NULL) {
        p += 6;
        while (*p == ' ') p++;
        if (*p >= '0' && *p <= '9') {
            g_state = (uint8_t)atoi(p);
        }
        if (strstr(line, "Invalid") != NULL) {
            g_valid = false;
        } else if (strstr(line, "Valid") != NULL) {
            g_valid = true;
        } else {
            g_valid = false;            /* 状态措辞不认识 → 按无效处理 */
        }
    } else {
        /* 非状态行出现 Valid/Invalid 字样也同步(兼容其它输出格式) */
        if (strstr(line, "Invalid") != NULL) {
            g_valid = false;
        } else if (strstr(line, "Valid") != NULL) {
            g_valid = true;
        }
    }

    /* ── 距离行: d:  224 mm ── */
    if ((p = strstr(line, "d:")) != NULL || (p = strstr(line, "D:")) != NULL) {
        p += 2;
        while (*p == ' ' || *p == '\t') p++;
        if (*p >= '0' && *p <= '9') {
            int32_t v = atoi(p);
            if (v >= LASER_MIN_VALID_MM && v <= LASER_MAX_VALID_MM) {
                g_mm = (uint16_t)v;
                g_last_tick = xTaskGetTickCount();
                g_have = g_valid;       /* 仅在状态有效时发布 */
            } else {
                /* 越界/哨兵值(如 0 / 8190): 判为无有效读数 */
                g_have = false;
#if LASER_OOR_PRINT
                {
                    static TickType_t last_print = 0;
                    TickType_t now = xTaskGetTickCount();
                    if ((now - last_print) > pdMS_TO_TICKS(2000)) {
                        last_print = now;
                        {
                            char out[64];
                            snprintf(out, sizeof(out),
                                     "LASER: out-of-range d=%ld ignored\r\n",
                                     (long)v);
                            uart0_sendStr(out);
                        }
                    }
                }
#endif
            }
        }
    }
}

/* ═══════════════ UART3 接收中断 (名字由 syscfg 宏展开为 UART3_IRQHandler) ═══════════════ */
void UART_3_INST_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;

    switch (DL_UART_getPendingInterrupt(UART_3_INST)) {
    case DL_UART_IIDX_RX: {
        uint8_t b = (uint8_t)DL_UART_receiveData(UART_3_INST);
        if (g_rxq != NULL) {
            (void)xQueueSendFromISR(g_rxq, &b, &woken);
        }
        break;
    }
    default:
        break;
    }
    portYIELD_FROM_ISR(woken);
}

/* ═══════════════ 对外 API ═══════════════ */
void laser_init(void)
{
    uint8_t dummy;

    if (g_rxq == NULL) {
        g_rxq = xQueueCreate(LASER_RX_QUEUE_LEN, sizeof(uint8_t));
    }

    /* 清空 RX FIFO 残留 */
    while (DL_UART_receiveDataCheck(UART_3_INST, &dummy)) {}

    NVIC_SetPriority(UART_3_INST_INT_IRQN, configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
    DL_UART_enableInterrupt(UART_3_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_3_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_3_INST_INT_IRQN);
}

bool laser_get_distance_mm(uint16_t *mm)
{
    if (mm == NULL) return false;
    if (!g_have) return false;
    if ((xTaskGetTickCount() - g_last_tick) > pdMS_TO_TICKS(LASER_STALE_MS)) {
        return false;                            /* 数据过期, 不参与控制 */
    }
    if (g_mm < LASER_MIN_VALID_MM || g_mm > LASER_MAX_VALID_MM) {
        return false;                            /* 双保险: 量程异常不发数 */
    }
    *mm = g_mm;
    return true;
}

uint8_t laser_get_state(void)
{
    return g_state;
}

bool laser_is_streaming(void)
{
    return g_streaming;
}

void laser_task(void *pvParameters)
{
    (void)pvParameters;

    uint8_t  b;
    char     line[LASER_LINE_MAX];
    uint8_t  len = 0;
    bool     data_seen = false;
    bool     diag_printed = false;
    TickType_t last_rx = xTaskGetTickCount();

    for (;;) {
        if (xQueueReceive(g_rxq, &b, pdMS_TO_TICKS(100)) == pdTRUE) {
            last_rx = xTaskGetTickCount();
            if (!data_seen) {
                data_seen = true;
                uart0_sendStr("LASER: data stream detected\r\n");
#if LASER_RAW_PRINT_ENABLE
                uart0_sendStr("LASER: raw line print ON (prefix L>)\r\n");
#endif
            }
            if (b == '\n' || b == '\r') {
                if (len > 0) {
                    line[len] = '\0';
                    laser_parse_line(line);
#if LASER_RAW_PRINT_ENABLE
                    {
                        static uint8_t raw_cnt = 0;
                        if (++raw_cnt >= LASER_RAW_PRINT_EVERY_N) {
                            raw_cnt = 0;
                            char out[80];
                            snprintf(out, sizeof(out), "L> %s\r\n", line);
                            uart0_sendStr(out);
                        }
                    }
#endif
                    len = 0;
                }
            } else if (len < (uint8_t)(sizeof(line) - 1)) {
                line[len++] = (char)b;
            } else {
                len = 0;                          /* 行过长: 丢弃重新同步 */
            }
            continue;                             /* 优先把 FIFO 排空 */
        }

        /* 空闲: 无数据诊断 */
        if ((xTaskGetTickCount() - last_rx) > pdMS_TO_TICKS(LASER_DIAG_MS)) {
            if (!diag_printed) {
                diag_printed = true;
                uart0_sendStr("LASER: no data - check module TX->PB3, "
                              "GND, VCC, baud 115200\r\n");
            }
        } else {
            diag_printed = false;
        }
    }
}
