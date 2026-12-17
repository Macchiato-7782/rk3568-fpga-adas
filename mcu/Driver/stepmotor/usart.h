/**
 * @file    usart.h  MSPM0适配
 */
#ifndef USART_H
#define USART_H
#include <stdint.h>
void usart_SendCmd(uint8_t *buf, uint8_t len);
#endif
