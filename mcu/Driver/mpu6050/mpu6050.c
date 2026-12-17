/**
 * @file    mpu6050.c
 * @brief   MPU6050 六轴传感器驱动实现 (硬件 I2C0 + Data-Ready 中断)
 *
 * @details I2C 后端移植自本工程旧版 Component/mpu6050/mspm0_i2c.c
 *          (在该芯片上已验证可用): 控制器模式 + TX/RX FIFO + 超时保护
 *          + SDA 被从机拉死时的总线解锁(SCL 打拍)。
 *          传感器部分只做寄存器直读, 不含 DMP; 采样率 100Hz、DLPF 42/44Hz、
 *          陀螺 ±500dps、加计 ±4g, 足够做后续的 yaw 角度环。
 */
#include "mpu6050/mpu6050.h"
#include "ti_msp_dl_config.h"

/* ── MPU6050 寄存器 ── */
#define MPU_SMPLRT_DIV      0x19
#define MPU_CONFIG          0x1A
#define MPU_GYRO_CONFIG     0x1B
#define MPU_ACCEL_CONFIG    0x1C
#define MPU_INT_PIN_CFG     0x37
#define MPU_INT_ENABLE      0x38
#define MPU_ACCEL_XOUT_H    0x3B
#define MPU_PWR_MGMT_1      0x6B
#define MPU_PWR_MGMT_2      0x6C
#define MPU_WHO_AM_I        0x75

/* ── 可调参数 ── */
#define MPU_I2C_TIMEOUT_LOOPS   200000u  /* 每次等待的超时循环数(调大=更耐受慢速从机) */
#define MPU_RESET_WAIT_MS       100u     /* 复位后等待 ms */
#define MPU_SMPLRT_DIV_VAL      9u       /* 采样率 = 1kHz/(1+该值) → 9 = 100Hz */
#define MPU_CONFIG_DLPF         0x03u    /* DLPF: 加计 44Hz / 陀螺 42Hz; 0x00=260Hz(噪声大) */

static bool     s_ready = false;
static uint32_t s_int_count = 0;
static float    s_gyro_bias = 0.0f;         /* 陀螺 Z 零偏 (dps), 由任务静止校准 */
static float    s_yaw = 0.0f;               /* 航向角 (度, 逆时针为正) */
static mpu6050_data_t s_last = {0};         /* 最近一次换算结果, 供 yaw 积分 */

/* 粗略毫秒延时(仅用于总线解锁/复位等待, 不要求精确) */
static void busy_delay_ms(uint32_t ms)
{
    volatile uint32_t i;
    while (ms-- != 0u) {
        for (i = 0; i < 8000u; i++) { /* ≈1ms @80MHz */ }
    }
}

/* ── I2C 底层 ── */

static void i2c_hw_init(void)
{
    /* SysConfig 生成的初始化(引脚复用/上拉/HiZ/时钟/复位) */
    SYSCFG_DL_I2C_MPU6050_init();
}

static void i2c_bus_recover(void)
{
    uint8_t i;

    /* 从机把 SDA 拉死时: 用 SCL 打拍让它释放 (旧工程同款做法) */
    DL_I2C_reset(I2C_MPU6050_INST);
    DL_GPIO_initDigitalOutput(GPIO_I2C_MPU6050_IOMUX_SCL);
    DL_GPIO_initDigitalInputFeatures(GPIO_I2C_MPU6050_IOMUX_SDA,
        DL_GPIO_INVERSION_DISABLE, DL_GPIO_RESISTOR_NONE,
        DL_GPIO_HYSTERESIS_DISABLE, DL_GPIO_WAKEUP_DISABLE);
    DL_GPIO_clearPins(GPIO_I2C_MPU6050_SCL_PORT, GPIO_I2C_MPU6050_SCL_PIN);
    DL_GPIO_enableOutput(GPIO_I2C_MPU6050_SCL_PORT, GPIO_I2C_MPU6050_SCL_PIN);

    for (i = 0u; i < 9u; i++) {
        DL_GPIO_clearPins(GPIO_I2C_MPU6050_SCL_PORT, GPIO_I2C_MPU6050_SCL_PIN);
        busy_delay_ms(1u);
        DL_GPIO_setPins(GPIO_I2C_MPU6050_SCL_PORT, GPIO_I2C_MPU6050_SCL_PIN);
        busy_delay_ms(1u);
        if (DL_GPIO_readPins(GPIO_I2C_MPU6050_SDA_PORT,
                             GPIO_I2C_MPU6050_SDA_PIN) != 0u) {
            break;                       /* SDA 已被释放 */
        }
    }
    i2c_hw_init();
}

static int i2c_wait_idle(void)
{
    uint32_t to = MPU_I2C_TIMEOUT_LOOPS;

    while ((DL_I2C_getControllerStatus(I2C_MPU6050_INST) &
            DL_I2C_CONTROLLER_STATUS_IDLE) == 0u) {
        if (--to == 0u) {
            return -1;
        }
    }
    return 0;
}

/* 写: [从机地址] [寄存器] [数据...] */
static int i2c_write_reg(uint8_t reg, const uint8_t *data, uint8_t len)
{
    uint8_t  tx[16];
    uint16_t total;
    uint16_t sent;
    uint32_t to;

    if (len == 0u || len > 15u) {
        return -1;
    }
    tx[0] = reg;
    for (uint8_t i = 0u; i < len; i++) {
        tx[i + 1u] = data[i];
    }
    total = (uint16_t)len + 1u;

    if (i2c_wait_idle() != 0) {
        i2c_bus_recover();
        return -1;
    }

    DL_I2C_flushControllerTXFIFO(I2C_MPU6050_INST);
    DL_I2C_clearInterruptStatus(I2C_MPU6050_INST,
                                DL_I2C_INTERRUPT_CONTROLLER_TX_DONE);
    sent = DL_I2C_fillControllerTXFIFO(I2C_MPU6050_INST, tx, total);
    DL_I2C_startControllerTransfer(I2C_MPU6050_INST, MPU6050_I2C_ADDR,
                                   DL_I2C_CONTROLLER_DIRECTION_TX, total);

    while (sent < total) {
        to = MPU_I2C_TIMEOUT_LOOPS;
        while ((DL_I2C_getRawInterruptStatus(I2C_MPU6050_INST,
                DL_I2C_INTERRUPT_CONTROLLER_TXFIFO_EMPTY)) == 0u) {
            if (--to == 0u) {
                i2c_bus_recover();
                return -1;
            }
        }
        sent += DL_I2C_fillControllerTXFIFO(I2C_MPU6050_INST, &tx[sent],
                                            (uint16_t)(total - sent));
    }

    to = MPU_I2C_TIMEOUT_LOOPS;
    while ((DL_I2C_getRawInterruptStatus(I2C_MPU6050_INST,
            DL_I2C_INTERRUPT_CONTROLLER_TX_DONE)) == 0u) {
        if (--to == 0u) {
            i2c_bus_recover();
            return -1;
        }
    }

    DL_I2C_flushControllerTXFIFO(I2C_MPU6050_INST);
    return 0;
}

/* 读: 先写寄存器地址, 再重复起始读 len 字节 */
static int i2c_read_regs(uint8_t reg, uint8_t *data, uint8_t len)
{
    uint16_t i = 0u;
    uint32_t to;

    if (len == 0u) {
        return -1;
    }
    if (i2c_wait_idle() != 0) {
        i2c_bus_recover();
        return -1;
    }

    DL_I2C_flushControllerTXFIFO(I2C_MPU6050_INST);
    DL_I2C_flushControllerRXFIFO(I2C_MPU6050_INST);
    DL_I2C_transmitControllerData(I2C_MPU6050_INST, reg);
    I2C_MPU6050_INST->MASTER.MCTR = I2C_MCTR_RD_ON_TXEMPTY_ENABLE;
    DL_I2C_clearInterruptStatus(I2C_MPU6050_INST,
                                DL_I2C_INTERRUPT_CONTROLLER_RX_DONE);
    DL_I2C_startControllerTransfer(I2C_MPU6050_INST, MPU6050_I2C_ADDR,
                                   DL_I2C_CONTROLLER_DIRECTION_RX, len);

    while ((DL_I2C_getRawInterruptStatus(I2C_MPU6050_INST,
            DL_I2C_INTERRUPT_CONTROLLER_RX_DONE)) == 0u) {
        if (!DL_I2C_isControllerRXFIFOEmpty(I2C_MPU6050_INST)) {
            if (i < len) {
                data[i++] = DL_I2C_receiveControllerData(I2C_MPU6050_INST);
            } else {
                (void)DL_I2C_receiveControllerData(I2C_MPU6050_INST);
            }
        }
        to = MPU_I2C_TIMEOUT_LOOPS;
        while (DL_I2C_isControllerRXFIFOEmpty(I2C_MPU6050_INST) &&
               ((DL_I2C_getRawInterruptStatus(I2C_MPU6050_INST,
                 DL_I2C_INTERRUPT_CONTROLLER_RX_DONE)) == 0u)) {
            if (--to == 0u) {
                I2C_MPU6050_INST->MASTER.MCTR = 0u;
                i2c_bus_recover();
                return -1;
            }
        }
    }

    while (!DL_I2C_isControllerRXFIFOEmpty(I2C_MPU6050_INST) && i < len) {
        data[i++] = DL_I2C_receiveControllerData(I2C_MPU6050_INST);
    }

    I2C_MPU6050_INST->MASTER.MCTR = 0u;
    DL_I2C_flushControllerTXFIFO(I2C_MPU6050_INST);
    DL_I2C_flushControllerRXFIFO(I2C_MPU6050_INST);

    return (i == len) ? 0 : -1;
}

static int write_reg8(uint8_t reg, uint8_t val)
{
    return i2c_write_reg(reg, &val, 1u);
}

/* ── 对外接口 ── */

uint8_t mpu6050_who_am_i(void)
{
    uint8_t v = 0u;

    if (i2c_read_regs(MPU_WHO_AM_I, &v, 1u) != 0) {
        return 0u;
    }
    return v;
}

bool mpu6050_is_ready(void)
{
    return s_ready;
}

void mpu6050_init(void)
{
    uint8_t who;

    /* 中断引脚: 清一次挂起标志, 打开 GPIOA 中断(与编码器共用 GROUP1) */
    DL_GPIO_clearInterruptStatus(GPIO_MPU6050_PORT, GPIO_MPU6050_PIN_INT_PIN);
    NVIC_ClearPendingIRQ(GPIOA_INT_IRQn);
    NVIC_SetPriority(GPIOA_INT_IRQn, 3);
    NVIC_EnableIRQ(GPIOA_INT_IRQn);

    /* 1) 复位 */
    (void)write_reg8(MPU_PWR_MGMT_1, 0x80u);
    busy_delay_ms(MPU_RESET_WAIT_MS);

    /* 2) WHO_AM_I 校验 (正常 0x68) */
    who = mpu6050_who_am_i();
    s_ready = (who == MPU6050_I2C_ADDR);

    /* 3) 唤醒: PLL 用 X 陀螺做时钟源(比内部 RC 稳) */
    (void)write_reg8(MPU_PWR_MGMT_1, 0x01u);
    (void)write_reg8(MPU_PWR_MGMT_2, 0x00u);          /* 六轴全开 */
    (void)write_reg8(MPU_SMPLRT_DIV, MPU_SMPLRT_DIV_VAL);
    (void)write_reg8(MPU_CONFIG, MPU_CONFIG_DLPF);
    (void)write_reg8(MPU_GYRO_CONFIG, MPU6050_GYRO_FS_SEL);
    (void)write_reg8(MPU_ACCEL_CONFIG, MPU6050_ACCEL_FS_SEL);
    (void)write_reg8(MPU_INT_PIN_CFG, 0x80u);         /* INT 低有效, 推挽, 50us 脉冲 */
    (void)write_reg8(MPU_INT_ENABLE, 0x01u);          /* 只开 Data-Ready */

    busy_delay_ms(10u);
}

bool mpu6050_read_raw(mpu6050_raw_t *out)
{
    uint8_t b[14];

    if (out == NULL) {
        return false;
    }
    if (i2c_read_regs(MPU_ACCEL_XOUT_H, b, 14u) != 0) {
        return false;
    }

    out->ax   = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
    out->ay   = (int16_t)(((uint16_t)b[2] << 8) | b[3]);
    out->az   = (int16_t)(((uint16_t)b[4] << 8) | b[5]);
    out->temp = (int16_t)(((uint16_t)b[6] << 8) | b[7]);
    out->gx   = (int16_t)(((uint16_t)b[8] << 8) | b[9]);
    out->gy   = (int16_t)(((uint16_t)b[10] << 8) | b[11]);
    out->gz   = (int16_t)(((uint16_t)b[12] << 8) | b[13]);
    return true;
}

bool mpu6050_read(mpu6050_data_t *out)
{
    mpu6050_raw_t raw;

    if (out == NULL) {
        return false;
    }
    if (!mpu6050_read_raw(&raw)) {
        return false;
    }

    /* 换算系数与 MPU6050_*_FS_SEL 对应: ±4g → 8192 LSB/g; ±500dps → 65.5 LSB/dps */
    out->ax = (float)raw.ax / 8192.0f;
    out->ay = (float)raw.ay / 8192.0f;
    out->az = (float)raw.az / 8192.0f;
    out->gx = (float)raw.gx / 65.5f;
    out->gy = (float)raw.gy / 65.5f;
    out->gz = (float)raw.gz / 65.5f;
    out->temp_c = (float)raw.temp / 340.0f + 36.53f;
    s_last = *out;                              /* 供 yaw 积分使用 */
    return true;
}

bool mpu6050_int_is_pending(void)
{
    return (DL_GPIO_getEnabledInterruptStatus(GPIO_MPU6050_PORT,
                                              GPIO_MPU6050_PIN_INT_PIN) != 0u);
}

void mpu6050_int_handler(void)
{
    DL_GPIO_clearInterruptStatus(GPIO_MPU6050_PORT, GPIO_MPU6050_PIN_INT_PIN);
    s_int_count++;
}

uint32_t mpu6050_int_count(void)
{
    return s_int_count;
}

/* ── yaw 积分 (角度环用) ── */

void mpu6050_set_gyro_bias(float bias_dps)
{
    s_gyro_bias = bias_dps;
}

float mpu6050_get_gyro_bias(void)
{
    return s_gyro_bias;
}

void mpu6050_yaw_reset(void)
{
    s_yaw = 0.0f;
}

void mpu6050_yaw_update(float dt_s)
{
    if (dt_s <= 0.0f || dt_s > 0.5f) {
        return;                                 /* 异常 dt 丢弃, 避免积分跳变 */
    }
    s_yaw += (s_last.gz - s_gyro_bias) * dt_s;
}

float mpu6050_get_yaw(void)
{
    return s_yaw;
}

float mpu6050_get_yaw_rate(void)
{
    return s_last.gz - s_gyro_bias;     /* dps; 逆时针(左转)为正 */
}
