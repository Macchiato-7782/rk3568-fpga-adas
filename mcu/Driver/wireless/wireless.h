/**
 * @file    wireless.h  无线串口 UART2 PB15(TX) PB16(RX) 115200
 */
#ifndef WIRELESS_H
#define WIRELESS_H
#include <stdint.h>

void wireless_init(void);
void wireless_send(uint8_t data);
void wireless_sendStr(const char *s);
int  wireless_available(void);
uint8_t wireless_read(void);

#endif
