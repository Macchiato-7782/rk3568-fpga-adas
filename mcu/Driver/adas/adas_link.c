/**
 * @file    adas_link.c  ADAS 决策帧链路实现 (UART1 / PB5=RX)
 *
 * @brief   接收在中断里逐字节组帧(与规格 §7 骨架一致), 校验 CRC8 后
 *          发布到全局快照; 看门狗由 adas_poll() 在任务上下文维护.
 */

#include "adas_link.h"
#include "ti_msp_dl_config.h"
#include "UART/uart0.h"

#include "FreeRTOS.h"
#include "task.h"

/* ═══════════════ 内部状态 ═══════════════ */

static volatile uint8_t  s_rx_buf[ADAS_FRAME_LEN];
static volatile uint8_t  s_rx_cnt = 0;

static volatile adas_frame_t s_frame;      /* 最近一帧有效数据 */
static volatile TickType_t   s_last_tick;  /* 最近有效帧时刻 */
static volatile bool         s_ever_valid = false;
static volatile bool         s_link_ok = false;

static volatile uint32_t s_frames = 0;
static volatile uint32_t s_crc_errs = 0;
static volatile uint32_t s_timeouts = 0;

/* CRC8: poly 0x07, init 0x00, 无反射/无末异或 (与 RK3568 端一致) */
static uint8_t adas_crc8(const uint8_t *d, int n)
{
    uint8_t crc = 0x00;
    for (int i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u)
                                : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

/* 逐字节组帧 (from_isr=true 时用 ISR 版 tick API) */
static void adas_rx_byte(uint8_t byte, bool from_isr)
{
    if (s_rx_cnt == 0) {
        if (byte == 0xAAu) s_rx_buf[s_rx_cnt++] = byte;
        return;
    }
    if (s_rx_cnt == 1) {
        if (byte == 0x55u) {
            s_rx_buf[s_rx_cnt++] = byte;
        } else {
            s_rx_cnt = (byte == 0xAAu) ? 1u : 0u;   /* 重新同步 */
        }
        return;
    }

    s_rx_buf[s_rx_cnt++] = byte;
    if (s_rx_cnt < ADAS_FRAME_LEN) return;
    s_rx_cnt = 0;                                   /* 收满 12 字节 */

    if (adas_crc8((const uint8_t *)&s_rx_buf[2], 9) != s_rx_buf[11]) {
        s_crc_errs++;
        return;                                     /* CRC 错 → 丢弃 */
    }
    if (s_rx_buf[3] != 0x01u || s_rx_buf[4] != 0x06u) {
        return;                                     /* 非决策帧/长度不符 → 忽略 */
    }

    s_frame.seq   = s_rx_buf[2];
    s_frame.state = s_rx_buf[5];
    s_frame.arrow = s_rx_buf[6];
    s_frame.light = s_rx_buf[7];
    s_frame.alarm = s_rx_buf[8];
    s_frame.lane  = s_rx_buf[9];
    s_frame.flags = s_rx_buf[10];

    s_last_tick = from_isr ? xTaskGetTickCountFromISR() : xTaskGetTickCount();
    s_ever_valid = true;
    s_frames++;
}

void UART_1_INST_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;

    switch (DL_UART_getPendingInterrupt(UART_1_INST)) {
    case DL_UART_IIDX_RX: {
        uint8_t b = (uint8_t)DL_UART_receiveData(UART_1_INST);
        adas_rx_byte(b, true);
        break;
    }
    default:
        break;
    }
    portYIELD_FROM_ISR(woken);
}

void adas_link_init(void)
{
    uint8_t dummy;

    s_rx_cnt = 0;
    s_link_ok = false;
    s_ever_valid = false;
    s_frames = 0; s_crc_errs = 0; s_timeouts = 0;

    /* 清空 RX FIFO 残留 */
    while (DL_UART_receiveDataCheck(UART_1_INST, &dummy)) {}

    NVIC_SetPriority(UART_1_INST_INT_IRQN, configLIBRARY_LOWEST_INTERRUPT_PRIORITY);
    DL_UART_enableInterrupt(UART_1_INST, DL_UART_INTERRUPT_RX);
    NVIC_ClearPendingIRQ(UART_1_INST_INT_IRQN);
    NVIC_EnableIRQ(UART_1_INST_INT_IRQN);
}

/* ═══════════════ 内置决策帧模拟器 (台架自测用) ═══════════════ */
#if ADAS_SIM_ENABLE
typedef struct {
    uint16_t    dur_ms;
    uint8_t     state, arrow, light, alarm, lane, flags;
    const char *name;
} adas_sim_phase_t;

static const adas_sim_phase_t s_sim[] = {
    {3000, 1,  2, 0x00, 0, 2, 1, "S_DRIVE (直行)"},
    {6000, 5,  1, 0x01, 0, 2, 1, "S_TURN_L (左变道)"},
    {3000, 1,  2, 0x00, 0, 2, 1, "S_DRIVE (直行)"},
    {6000, 6,  3, 0x02, 0, 2, 1, "S_TURN_R (右变道)"},
    {3000, 1,  2, 0x00, 0, 2, 1, "S_DRIVE (直行)"},
    {3000, 3,  0, 0x04, 0, 2, 1, "S_RED_STOP (红灯停)"},
    {3000, 1,  2, 0x00, 0, 2, 1, "S_DRIVE (直行)"},
    {3000, 9,  0, 0x04, 3, 2, 1, "S_PED_BRAKE (行人急刹+报警)"},
    {3000, 1,  2, 0x00, 0, 2, 1, "S_DRIVE (直行)"},
    {3000, 1,  1, 0x01, 0, 2, 0, "只亮灯 (flags.b0=0, 电机停)"},
    {1500, 0,  0, 0x00, 0, 2, 0, "S_INIT (停)"},
};
#define ADAS_SIM_N       (sizeof(s_sim) / sizeof(s_sim[0]))
#define ADAS_SIM_SILENT_MS  1500u   /* 末段完全静默 → 触发 500ms 看门狗 */

static uint32_t s_sim_t = 0;
static uint8_t  s_sim_seq = 0;
static uint8_t  s_sim_last = 0xFF;

static void adas_sim_step(void)
{
    uint32_t total = ADAS_SIM_SILENT_MS;
    uint32_t acc = 0;
    unsigned i;

    for (i = 0; i < ADAS_SIM_N; i++) total += s_sim[i].dur_ms;

    uint32_t t = s_sim_t;
    s_sim_t = (s_sim_t + 20u) % total;          /* adas_poll 每 20ms 调一次 */

    for (i = 0; i < ADAS_SIM_N; i++) {
        acc += s_sim[i].dur_ms;
        if (t < acc) {
            if (s_sim_last != (uint8_t)i) {
                s_sim_last = (uint8_t)i;
                uart0_sendStr("ADAS-SIM: ");
                uart0_sendStr(s_sim[i].name);
                uart0_sendStr("\r\n");
            }
            uint8_t f[ADAS_FRAME_LEN];
            f[0] = 0xAA; f[1] = 0x55; f[2] = s_sim_seq++;
            f[3] = 0x01; f[4] = 0x06;
            f[5]  = s_sim[i].state;
            f[6]  = s_sim[i].arrow;
            f[7]  = s_sim[i].light;
            f[8]  = s_sim[i].alarm;
            f[9]  = s_sim[i].lane;
            f[10] = s_sim[i].flags;
            f[11] = adas_crc8(&f[2], 9);
            for (uint8_t k = 0; k < ADAS_FRAME_LEN; k++) {
                adas_rx_byte(f[k], false);      /* 走真实解析路径(含CRC校验) */
            }
            return;
        }
    }

    /* 静默段: 不注入任何帧 → 看门狗 500ms 后应停车 + 熄灯 */
    if (s_sim_last != 0xFEu) {
        s_sim_last = 0xFEu;
        uart0_sendStr("ADAS-SIM: silence -> watchdog test\r\n");
    }
}
#endif /* ADAS_SIM_ENABLE */

void adas_poll(void)
{
#if ADAS_SIM_ENABLE
    adas_sim_step();
#endif
    TickType_t now = xTaskGetTickCount();
    bool ok = s_ever_valid &&
              ((now - s_last_tick) <= pdMS_TO_TICKS(ADAS_TIMEOUT_MS));

    if (s_link_ok && !ok) {
        s_timeouts++;                    /* 本周期刚失效: 记一次看门狗 */
    }
    s_link_ok = ok;
}

void adas_get_frame(adas_frame_t *out)
{
    if (out == NULL) return;
    out->seq   = s_frame.seq;
    out->state = s_frame.state;
    out->arrow = s_frame.arrow;
    out->light = s_frame.light;
    out->alarm = s_frame.alarm;
    out->lane  = s_frame.lane;
    out->flags = s_frame.flags;
}

bool adas_link_ok(void)
{
    return s_link_ok;
}

bool adas_link_engaged(void)
{
    return s_ever_valid;
}

bool adas_driving_enabled(void)
{
    return (s_link_ok && (s_frame.flags & 0x01u) != 0u);
}

bool adas_watchdog_timeout(void)
{
    return (s_ever_valid && !s_link_ok);
}

void adas_get_stats(uint32_t *frames, uint32_t *crc_errs, uint32_t *timeouts)
{
    if (frames)   *frames = s_frames;
    if (crc_errs) *crc_errs = s_crc_errs;
    if (timeouts) *timeouts = s_timeouts;
}
