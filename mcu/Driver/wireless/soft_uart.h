/**
 * @file    soft_uart.h  软件串口 PB15(TX) PB16(RX) 115200
 */
#ifndef SOFT_UART_H
#define SOFT_UART_H
#include <stdint.h>

void suart_init(void);
void suart_send(uint8_t data);
void suart_sendStr(const char *s);
int  suart_available(void);
uint8_t suart_read(void);

#endif
