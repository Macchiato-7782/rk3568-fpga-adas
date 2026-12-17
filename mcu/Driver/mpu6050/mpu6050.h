/**
 * @file    mpu6050.h
 * @brief   MPU6050 六轴陀螺仪/加速度计驱动 (硬件 I2C0 + Data-Ready 中断)
 *
 * @note    接线 (2026-09-30 实测):
 *            SDA = PA28 (I2C0_SDA)   SCL = PA31 (I2C0_SCL)   Fast Mode 400kHz
 *            INT = PA7  (Data-Ready, 下降沿, 输入上拉)
 *          与 OLED 的软件 I2C(PA0/PA1) 完全独立, 互不干扰。
 *
 *          本驱动**只做寄存器直读**(不含 InvenSense DMP), 用途是先把硬件确认下来:
 *          能读到 WHO_AM_I=0x68、INT 计数在涨、数据随姿态变化 → 硬件+接线+I2C 都正常。
 *          后续角度环可以直接用 mpu6050_read() 的 gyro Z 做积分。
 *
 *          SysConfig 侧配置 (main.syscfg):
 *            I2C_MPU6050 : I2C0, PA28=SDA, PA31=SCL, 400kHz
 *            GPIO_MPU6050: PA7 = PIN_INT, 输入/上拉/下降沿/优先级3
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

/** I2C 从机地址 (AD0=0 → 0x68; 模块上 AD0 接高 → 0x69) */
#define MPU6050_I2C_ADDR        0x68

/* ── 量程(在 mpu6050_init 里写入传感器, 换算系数与之对应) ──
 *   陀螺 GYRO_FS_SEL: 0x00=±250(131.0 LSB/dps) 0x08=±500(65.5)
 *                     0x10=±1000(32.8)         0x18=±2000(16.4)
 *   加计 ACCEL_FS_SEL: 0x00=±2g(16384 LSB/g)  0x08=±4g(8192)
 *                     0x10=±8g(4096)           0x18=±16g(2048)
 *   调大=量程更大但分辨率更低(转弯/急刹一般 ±500dps、±4g 够用) */
#define MPU6050_GYRO_FS_SEL     0x08
#define MPU6050_ACCEL_FS_SEL    0x08

/** 原始读数 (与传感器寄存器一一对应) */
typedef struct {
    int16_t ax, ay, az;     /**< 加速度原始值 */
    int16_t temp;           /**< 温度原始值 */
    int16_t gx, gy, gz;     /**< 角速度原始值 */
} mpu6050_raw_t;

/** 换算后的物理量 */
typedef struct {
    float ax, ay, az;       /**< 加速度 (g)   */
    float gx, gy, gz;       /**< 角速度 (dps) */
    float temp_c;           /**< 温度 (℃)    */
} mpu6050_data_t;

/** 初始化: 复位→唤醒→量程/滤波/采样率→开 Data-Ready 中断; 并打开 GPIOA 中断 */
void    mpu6050_init(void);

/** 读 WHO_AM_I (正常应为 0x68) */
uint8_t mpu6050_who_am_i(void);

/** WHO_AM_I 是否为 0x68 (初始化成功标志) */
bool    mpu6050_is_ready(void);

/** 突发读 14 字节原始数据 (accel 6 + temp 2 + gyro 6)。成功返回 true */
bool    mpu6050_read_raw(mpu6050_raw_t *out);

/** 读并换算为 g / dps / ℃。成功返回 true */
bool    mpu6050_read(mpu6050_data_t *out);

/* ── Data-Ready 中断 (PA7) ──
 *   在 GROUP1_IRQHandler 里:
 *       if (mpu6050_int_is_pending()) mpu6050_int_handler();
 *   采样任务可用 mpu6050_int_count() 判断中断是否在正常工作(约 100 次/秒)。 */
bool     mpu6050_int_is_pending(void);
void     mpu6050_int_handler(void);
uint32_t mpu6050_int_count(void);

/* ── yaw 积分 (供航向保持/角度环使用) ──
 *   用法(采样任务里, 每次成功读取后调用一次):
 *       if (mpu6050_read(&d)) { mpu6050_yaw_update(dt_s); }
 *   符号约定: **逆时针(从车顶看, 车头向左转)为 yaw 增大**;
 *   若 MPU 贴反(Z 轴朝下)则符号相反, 用 heading_hold 的 YAW_HOLD_SIGN 纠正。 */
void  mpu6050_set_gyro_bias(float bias_dps);   /**< 静止校准得到的陀螺 Z 零偏 */
float mpu6050_get_gyro_bias(void);
void  mpu6050_yaw_reset(void);                 /**< yaw 归零 */
void  mpu6050_yaw_update(float dt_s);          /**< 用最近一次读数积分一步 */
float mpu6050_get_yaw(void);                   /**< 当前 yaw (度) */
float mpu6050_get_yaw_rate(void);              /**< 当前偏航角速度 (dps, 已扣零偏, 逆时针为正) */

#endif /* MPU6050_H */
