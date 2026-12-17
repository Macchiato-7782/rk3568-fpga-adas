/**
 * @file    encoder.c
 * @brief   双路编码器: E1 QEI(PA26/PA30)左轮 + E2 GPIO(PA8/PA9)右轮
 */

#include "encoder/encoder.h"
#include "ti_msp_dl_config.h"

/* ====== 左轮 QEI (TIMG8) ====== */
#define QEI_MAX  65535U
#define QEI_HALF 32768
static int32_t  g_l_count = 0;
static uint16_t g_l_raw   = 0;
static int32_t  g_l_rpt    = 0;

static void update_left(void)
{
    uint16_t n = (uint16_t)DL_TimerG_getTimerCount(QEI_ENCODER_LEFT_INST);
    int32_t  d = (int32_t)n - (int32_t)g_l_raw;
    if (d > QEI_HALF)      d -= (int32_t)(QEI_MAX + 1U);
    else if (d < -QEI_HALF) d += (int32_t)(QEI_MAX + 1U);
    g_l_count += d;
    g_l_raw = n;
}

/* ====== 右轮 GPIO 正交解码 ====== */
#define R_PORT   GPIO_ENCODER_RIGHT_PORT
#define R_A_PIN  GPIO_ENCODER_RIGHT_PIN_RIGHT_A_PIN
#define R_B_PIN  GPIO_ENCODER_RIGHT_PIN_RIGHT_B_PIN
#define R_PINS   (R_A_PIN | R_B_PIN)

static int32_t  g_r_count = 0;
static uint8_t  g_r_state = 0;
static int32_t  g_r_rpt   = 0;

static uint8_t read_r_state(void)
{
    uint32_t p = DL_GPIO_readPins(R_PORT, R_PINS);
    return (uint8_t)((((p & R_A_PIN) ? 1U : 0U) << 1) |
                     ((p & R_B_PIN) ? 1U : 0U));
}

void encoder_right_irq_handler(void)
{
    uint32_t pend = DL_GPIO_getEnabledInterruptStatus(R_PORT, R_PINS);
    if ((pend & R_PINS) == 0U) return;

    uint8_t s = read_r_state();
    uint8_t idx = (uint8_t)((g_r_state << 2) | s);
    static const int8_t quad[16] = {
         0, -1,  1,  0,  1,  0,  0, -1,
        -1,  0,  0,  1,  0,  1, -1,  0
    };
    g_r_count += (int32_t)quad[idx];
    g_r_state = s;
    DL_GPIO_clearInterruptStatus(R_PORT, pend & R_PINS);
}

int encoder_right_int_is_pending(void)
{
    return (DL_GPIO_getEnabledInterruptStatus(R_PORT, R_PINS) != 0U);
}

/* ====== 公开接口 ====== */

void encoder_init(void)
{
    g_l_raw = (uint16_t)DL_TimerG_getTimerCount(QEI_ENCODER_LEFT_INST);
    g_l_count = 0; g_l_rpt = 0;
    g_r_state = read_r_state();
    g_r_count = 0; g_r_rpt = 0;

    DL_GPIO_clearInterruptStatus(R_PORT, R_PINS);
    NVIC_ClearPendingIRQ(GPIOA_INT_IRQn);
    NVIC_SetPriority(GPIOA_INT_IRQn, 3);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);
    DL_TimerG_startCounter(QEI_ENCODER_LEFT_INST);
}

void encoder_reset(void)
{
    DL_TimerG_stopCounter(QEI_ENCODER_LEFT_INST);
    DL_TimerG_setTimerCount(QEI_ENCODER_LEFT_INST, 0);
    g_l_raw = 0; g_l_count = 0; g_l_rpt = 0;
    g_r_state = read_r_state();
    g_r_count = 0; g_r_rpt = 0;
    DL_TimerG_startCounter(QEI_ENCODER_LEFT_INST);
}

void encoder_get_data(encoder_data_t *data)
{
    if (!data) return;
    update_left();

    int32_t l = g_l_count, r = g_r_count;
    data->left_count  = -l;  data->right_count = -r;
    data->left_delta  = -(l - g_l_rpt);
    data->right_delta = -(r - g_r_rpt);
    g_l_rpt = l; g_r_rpt = r;
}

int32_t encoder_delta_to_rpm10(int32_t delta, uint32_t period_ms)
{
    if (period_ms == 0U) return 0;
    return (int32_t)(((int64_t)delta * 600000) /
                     ((int64_t)ENCODER_COUNTS_PER_REV * period_ms));
}
