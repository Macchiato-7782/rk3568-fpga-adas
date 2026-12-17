/**
 * @file    wireless.c  硬件UART2 PB15(TX) PB16(RX) 115200
 */

#include "wireless.h"
#include "ti_msp_dl_config.h"

void wireless_init(void)
{
    /* SYSCFG_DL_init() 已配好UART2 */
}

void wireless_send(uint8_t data)
{
    DL_UART_transmitDataBlocking(UART_2_INST, data);
}

void wireless_sendStr(const char *s)
{
    while (*s) wireless_send((uint8_t)*s++);
}

int wireless_available(void)
{
    return !DL_UART_isRXFIFOEmpty(UART_2_INST);
}

uint8_t wireless_read(void)
{
    return DL_UART_receiveData(UART_2_INST);
}
