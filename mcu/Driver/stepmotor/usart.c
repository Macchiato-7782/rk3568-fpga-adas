/**
 * @file    usart.c  MSPM0 UART0适配
 */
#include "usart.h"
#include "ti_msp_dl_config.h"

void usart_SendCmd(uint8_t *buf, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++)
        DL_UART_transmitDataBlocking(UART_0_INST, buf[i]);
}
