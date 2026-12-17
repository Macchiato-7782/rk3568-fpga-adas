/**
 * @file    soft_uart.c  软件串口 PB15(TX) PB16(RX) 115200bps
 *          TX: 阻塞发送  RX: GPIO下降沿中断+环形缓冲
 */

#include "soft_uart.h"
#include "ti_msp_dl_config.h"

#define BIT_T  694U  /* 80M/115200 */

/* ====== TX ====== */
void suart_send(uint8_t d)
{
    /* 起始位 */
    GPIOB->DOUT31_0_CLR = (1U << 15);  delay_cycles(BIT_T);
    /* 8数据位 LSB first */
    for (int i = 0; i < 8; i++) {
        if (d & 1) GPIOB->DOUT31_0_SET = (1U << 15);
        else       GPIOB->DOUT31_0_CLR = (1U << 15);
        d >>= 1;  delay_cycles(BIT_T);
    }
    /* 停止位 */
    GPIOB->DOUT31_0_SET = (1U << 15);  delay_cycles(BIT_T);
}

void suart_sendStr(const char *s)
{
    while (*s) suart_send((uint8_t)*s++);
}

/* ====== RX 环形缓冲 ====== */
static volatile uint8_t rx_buf[64];
static volatile uint8_t rx_w, rx_r;

int suart_available(void) { return (rx_w - rx_r) & 63; }

uint8_t suart_read(void)
{
    while (!suart_available());
    uint8_t d = rx_buf[rx_r];
    rx_r = (rx_r + 1) & 63;
    return d;
}

/* ====== RX ISR (下降沿触发) ====== */
void suart_rx_isr(void)
{
    /* 等start bit中间 (0.5 bit) */
    delay_cycles(BIT_T / 2);

    uint8_t d = 0;
    for (int i = 0; i < 8; i++) {
        delay_cycles(BIT_T);                    /* 到数据位中间 */
        if (GPIOB->DIN31_0 & (1U << 16)) d |= (1 << i);
    }
    delay_cycles(BIT_T);                        /* 等stop bit结束 */
    rx_buf[rx_w] = d;
    rx_w = (rx_w + 1) & 63;
}

/* ====== 初始化 ====== */
void suart_init(void)
{
    /* PB15→输出HIGH (TX空闲) */
    GPIOB->DOUT31_0_SET = (1U << 15);
    GPIOB->DOE31_0_SET  = (1U << 15);

    /* PB16→输入+上拉+下降沿中断 */
    GPIOB->DOUT31_0_SET = (1U << 16);       /* 先输出1 */
    GPIOB->DOE31_0_SET  = (1U << 16);       /* 使能输出 */
    GPIOB->DOE31_0_CLR  = (1U << 16);       /* 切回输入(上拉生效) */

    /* 使能PB16中断 */
    GPIOB->IMASK31_0_SET = (1U << 16);      /* 中断使能 */
    GPIOB->POLARITY31_0_CLR = (1U << 16);   /* bit16: 0=下降沿 */
    NVIC_EnableIRQ(GPIOB_INT_IRQn);
}
