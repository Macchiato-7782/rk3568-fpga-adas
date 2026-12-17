/**
 * @file    delay.h  MSPM0适配
 */
#ifndef DELAY_H
#define DELAY_H
#include "ti_msp_dl_config.h"
#define delay_ms(x) delay_cycles(CPUCLK_FREQ / 1000 * (x))
#endif
