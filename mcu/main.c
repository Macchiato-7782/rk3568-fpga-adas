/**
 * @file    main.c  M0_Templant_FreeRTOS
 *   OLED: PA0/PA1  KEY: PA12  LED: PB22  UART0: PA10/PA11
 *   E1(QEI): PA26/PA30  E2(GPIO): PA8/PA9
 *   TB6612: PWM=PB26/PB27  DIR=PB13/PB12/PB8/PB9
 */

#include "ti_msp_dl_config.h"
#include "led/led.h"
#include "led/key.h"
#include "UART/uart0.h"
#include "tb6612/tb6612.h"
#include "encoder/encoder.h"
#include "task/app_tasks.h"

static void prvSetupHardware(void)
{
    SYSCFG_DL_init();
    led_init();
    key_init();
    uart0_init();
    tb6612_init();
    encoder_init();

}

int main(void)
{
    prvSetupHardware();
    uart0_sendStr("M0 Car Ready | 80MHz | LC/Str/T5\r\n");
    app_tasks_start();
    while (1) {}
}