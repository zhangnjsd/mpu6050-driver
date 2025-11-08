/**
 * @file mpu6050.h
 * @author Shizuku
 * @brief MPU6050 I2C Driver Implementation
 * @version 0.2
 */

/*
    Usage: 
        1. Call mpu6050_init() to initialize the device
            - Parameters: 
                - i2c_master_bus_handle_t *bus_handle: Pointer to store the created I2C master bus handle
                - i2c_master_dev_handle_t *dev_handle: Pointer to store the created I2C master device handle
                - mpu6050_setup_t *setup: Pointer to MPU6050 setup configuration structure
        2. Use modelized functions to read sensor data or configure the device
        3. Call mpu6050_deinit() to deinitialize and remove the MPU6050 I2C device
            - Parameters:
                - i2c_master_bus_handle_t bus_handle: I2C master bus handle
                - i2c_master_dev_handle_t dev_handle: I2C master device handle
    2025/10 by Shizuku
*/

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include <math.h>

#define I2C_MASTER_SCL_IO           CONFIG_I2C_MASTER_SCL       /*!< GPIO number used for I2C master clock */
#define I2C_MASTER_SDA_IO           CONFIG_I2C_MASTER_SDA       /*!< GPIO number used for I2C master data  */
#define I2C_MASTER_NUM              I2C_NUM_0                   /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ          CONFIG_I2C_MASTER_FREQUENCY /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE   0                           /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0                           /*!< I2C master doesn't need buffer */
#define I2C_MASTER_TIMEOUT_MS       1000

#define MPU6050_SENSOR_ADDR         0x68                        /*!< Address of the MPU6050 sensor */
#define MPU6050_RESET_BIT           7

/* ======================================= 电源与时钟管理寄存器 ====================================== */
#define MPU6050_REG_PWR_MGMT_1      0x6B                        /*!< 电源管理 1 */
#define MPU6050_DEVICE_RESET        7                           /*!< 设备复位位 */
#define MPU6050_SLEEP               6                           /*!< 睡眠模式控制位 */
#define MPU6050_CLKSEL              0                           /*!< 时钟源选择 [2:0] */

#define MPU6050_REG_PWR_MGMT_2      0x6C                        /*!< 电源管理 2 */
#define MPU6050_ACCEL_X_EN          5                           /*!< 加速度计 X 轴使能 */
#define MPU6050_ACCEL_Y_EN          4                           /*!< 加速度计 Y 轴使能 */
#define MPU6050_ACCEL_Z_EN          3                           /*!< 加速度计 Z 轴使能 */
#define MPU6050_GYRO_X_EN           2                           /*!< 陀螺仪 X 轴使能 */
#define MPU6050_GYRO_Y_EN           1                           /*!< 陀螺仪 Y 轴使能 */
#define MPU6050_GYRO_Z_EN           0                           /*!< 陀螺仪 Z 轴使能 */

/* ======================================== 采样与配置寄存器 ======================================== */
#define MPU6050_SMPLRT_DIV_REG      0x19                        /*!< 采样率分频寄存器 */

#define MPU6050_CONFIG_REG          0x1A                        /*!< 配置寄存器 */
#define MPU6050_DLPF_CFG            0                           /*!< 数字低通滤波器配置 [2:0] */
#define MPU6050_EXT_SYNC_SET        3                           /*!< 外部同步设置 [2:0] */

/* ========================================= 陀螺仪配置寄存器 ======================================= */
#define MPU6050_GYRO_CONFIG         0x1B                        /*!< 陀螺仪配置 */
#define MPU6050_GYRO_FS_SEL         3                           /*!< 陀螺仪满量程范围选择 [1:0] */
#define MPU6050_GYRO_FS_250         0                           /*!< ±250 °/s */
#define MPU6050_GYRO_FS_500         1                           /*!< ±500 °/s */
#define MPU6050_GYRO_FS_1000        2                           /*!< ±1000 °/s */
#define MPU6050_GYRO_FS_2000        3                           /*!< ±2000 °/s */
#define MPU6050_GYRO_SELFTEST_X     7                           /*!< X 轴陀螺仪自检 */
#define MPU6050_GYRO_SELFTEST_Y     6                           /*!< Y 轴陀螺仪自检 */
#define MPU6050_GYRO_SELFTEST_Z     5                           /*!< Z 轴陀螺仪自检 */

/* ======================================== 加速度计配置寄存器 ======================================= */
#define MPU6050_ACCEL_CONFIG        0x1C                        /*!< 加速度计配置 */
#define MPU6050_ACCEL_FS_SEL        3                           /*!< 加速度计满量程范围选择 [1:0] */
#define MPU6050_ACCEL_FS_2G         0                           /*!< ±2 g */
#define MPU6050_ACCEL_FS_4G         1                           /*!< ±4 g */
#define MPU6050_ACCEL_FS_8G         2                           /*!< ±8 g */
#define MPU6050_ACCEL_FS_16G        3                           /*!< ±16 g */
#define MPU6050_ACCEL_SELFTEST_X    7                           /*!< X 轴加速度计自检 */
#define MPU6050_ACCEL_SELFTEST_Y    6                           /*!< Y 轴加速度计自检 */
#define MPU6050_ACCEL_SELFTEST_Z    5                           /*!< Z 轴加速度计自检 */

/* =========================================== 数据寄存器 ========================================== */
#define MPU6050_ACCEL_XOUT_H        0x3B                        /*!< 加速度计 X 高字节 */
#define MPU6050_ACCEL_XOUT_L        0x3C                        /*!< 加速度计 X 低字节 */
#define MPU6050_ACCEL_YOUT_H        0x3D                        /*!< 加速度计 Y 高字节 */
#define MPU6050_ACCEL_YOUT_L        0x3E                        /*!< 加速度计 Y 低字节 */
#define MPU6050_ACCEL_ZOUT_H        0x3F                        /*!< 加速度计 Z 高字节 */
#define MPU6050_ACCEL_ZOUT_L        0x40                        /*!< 加速度计 Z 低字节 */

#define MPU6050_TEMP_OUT_H          0x41                        /*!< 温度高字节 */
#define MPU6050_TEMP_OUT_L          0x42                        /*!< 温度低字节 */

#define MPU6050_GYRO_XOUT_H         0x43                        /*!< 陀螺仪 X 高字节 */
#define MPU6050_GYRO_XOUT_L         0x44                        /*!< 陀螺仪 X 低字节 */
#define MPU6050_GYRO_YOUT_H         0x45                        /*!< 陀螺仪 Y 高字节 */
#define MPU6050_GYRO_YOUT_L         0x46                        /*!< 陀螺仪 Y 低字节 */
#define MPU6050_GYRO_ZOUT_H         0x47                        /*!< 陀螺仪 Z 高字节 */
#define MPU6050_GYRO_ZOUT_L         0x48                        /*!< 陀螺仪 Z 低字节 */

/* ======================================= 中断与 FIFO 寄存器 ======================================= */
#define MPU6050_USER_CTRL           0x6A                        /*!< 用户控制寄存器 */
#define MPU6050_FIFO_EN             0                           /*!< FIFO 使能 */
#define MPU6050_I2C_MST_EN          5                           /*!< I²C 主模式使能 */
#define MPU6050_FIFO_RESET          2                           /*!< FIFO 复位 */
#define MPU6050_I2C_IF_DIS          4                           /*!< I²C 接口禁用 */

#define MPU6050_FIFO_EN_REG         0x23                        /*!< FIFO 使能寄存器 */
#define MPU6050_FIFO_TEMP_EN        7                           /*!< 温度数据 FIFO 使能 */
#define MPU6050_FIFO_GYRO_X_EN      6                           /*!< 陀螺仪 X FIFO 使能 */
#define MPU6050_FIFO_GYRO_Y_EN      5                           /*!< 陀螺仪 Y FIFO 使能 */
#define MPU6050_FIFO_GYRO_Z_EN      4                           /*!< 陀螺仪 Z FIFO 使能 */
#define MPU6050_FIFO_ACCEL_EN       3                           /*!< 加速度计 FIFO 使能 */

#define MPU6050_INT_ENABLE          0x38                        /*!< 中断使能寄存器 */
#define MPU6050_INT_FIFO_OVF        4                           /*!< FIFO 溢出中断使能 */
#define MPU6050_INT_I2C_MST         3                           /*!< I²C 主机中断使能 */
#define MPU6050_INT_DMP             1                           /*!< DMP 中断使能 */
#define MPU6050_INT_DATA_RDY        0                           /*!< 数据就绪中断使能 */

#define MPU6050_INT_STATUS          0x3A                        /*!< 中断状态寄存器 */
#define MPU6050_INT_FIFO_OVF_STATUS 4                           /*!< FIFO 溢出中断状态 */
#define MPU6050_INT_I2C_MST_STATUS  3                           /*!< I²C 主机中断状态 */
#define MPU6050_INT_DMP_STATUS      1                           /*!< DMP 中断状态 */
#define MPU6050_INT_DATA_RDY_STATUS 0                           /*!< 数据就绪中断状态 */ 

static const char *TAG = "MPU6050";

/**
 * @brief MPU6050 setup configuration structure
 */
typedef struct mpu6050_setup_t
{
    uint8_t power_mgmt;                                         /*!< Power management settings */
    uint8_t gyro_fs_sel;                                        /*!< Gyroscope full scale selection */
    uint8_t accel_fs_sel;                                       /*!< Accelerometer full scale selection */
    uint8_t dlpf_cfg;                                           /*!< Digital low pass filter configuration */
    uint8_t smplrt_div;                                         /*!< Sample rate divider */
    uint8_t int_enable;                                         /*!< Interrupt enable settings */
    uint8_t fifo_enable;                                        /*!< FIFO enable settings */
    uint8_t user_ctrl;                                          /*!< User control settings */
} mpu6050_setup_t;

/**
 * @brief Accelerometer data structure (normalized sensor data)
 */
typedef struct {
    float x;                                                    /*!< Accelerometer X-axis (g) */
    float y;                                                    /*!< Accelerometer Y-axis (g) */
    float z;                                                    /*!< Accelerometer Z-axis (g) */
} mpu6050_accel_data_t;

/**
 * @brief Gyroscope data structure (normalized sensor data)
 */
typedef struct {
    float x;                                                    /*!< Gyroscope X-axis (°/s) */
    float y;                                                    /*!< Gyroscope Y-axis (°/s) */
    float z;                                                    /*!< Gyroscope Z-axis (°/s) */
} mpu6050_gyro_data_t;

/**
 * @brief Angle data structure (integrated from gyroscope)
 */
typedef struct {
    float x;                                                    /*!< Angle around X-axis (degrees) */
    float y;                                                    /*!< Angle around Y-axis (degrees) */
    float z;                                                    /*!< Angle around Z-axis (degrees) */
} mpu6050_angle_data_t;

/**
 * @brief Quaternion data structure (for 3D orientation representation)
 */
typedef struct {
    float w;                                                    /*!< Scalar (real) part of quaternion */
    float x;                                                    /*!< Imaginary X component */
    float y;                                                    /*!< Imaginary Y component */
    float z;                                                    /*!< Imaginary Z component */
} mpu6050_quaternion_t;

/**
 * @brief Complementary filter context structure
 */
typedef struct {
    float angle_x;                                              /*!< Filtered angle around X-axis (degrees) */
    float angle_y;                                              /*!< Filtered angle around Y-axis (degrees) */
    float angle_z;                                              /*!< Filtered angle around Z-axis (degrees) */
    float alpha;                                                /*!< Filter coefficient (0.0~1.0, typically 0.98) */
} mpu6050_complementary_filter_t;

/**
 * @brief Temperature compensation structure
 */
typedef struct {
    float temp_ref;                                             /*!< Reference temperature (°C) */
    float gyro_temp_coeff;                                      /*!< Gyroscope temperature coefficient (LSB/°C) */
    float accel_temp_coeff;                                     /*!< Accelerometer temperature coefficient (LSB/°C) */
} mpu6050_temp_compensation_t;

/**
 * @brief Z-axis angle tracker structure (for rapid Z-axis change detection)
 */
typedef struct {
    float z_angle;                                              /*!< Accumulated Z-axis angle (degrees) */
    int16_t z_gyro_offset;                                      /*!< Z-axis gyroscope zero offset (for bias correction) */
    float z_drift_rate;                                         /*!< Z-axis drift rate (degrees/second, for dynamic compensation) */
    uint32_t last_time_ms;                                      /*!< Last update timestamp (milliseconds) */
    mpu6050_temp_compensation_t *temp_comp;                     /*!< Pointer to temperature compensation (optional, can be NULL) */
    uint32_t last_correction_time_ms;                           /*!< Last time when small change correction was checked (milliseconds) */
    float last_corrected_z_angle;                               /*!< Z-axis angle value at last correction check (degrees) */
} mpu6050_z_axis_tracker_t;


/**
 * @brief Default MPU6050 setup configuration
 * - power_mgmt: 0x00 (Normal operation, PLL with X axis gyroscope reference)
 * - gyro_fs_sel: 0x18 (Gyro ±2000 °/s, no self-test)
 * - accel_fs_sel: 0x01 (Accel ±2g)
 * - dlpf_cfg: 0x06 (Digital low pass filter configuration)
 * - smplrt_div: 0x09 (800 Hz sample rate)
 * - int_enable: 0x00 (No interrupts enabled)
 * - fifo_enable: 0x00 (FIFO disabled)
 * - user_ctrl: 0x00 (Standard mode)
 */
#define MPU6050_SETUP_DEFAULT()                                                         \
    {                                                                                   \
        .power_mgmt = 0x00,                                                             \
        .gyro_fs_sel = 0x18,                                                            \
        .accel_fs_sel = 0x01,                                                           \
        .dlpf_cfg = 0x06,                                                               \
        .smplrt_div = 0x09,                                                             \
        .int_enable = 0x00,                                                             \
        .fifo_enable = 0x00,                                                            \
        .user_ctrl = 0x00                                                               \
    }

/**
 * @brief Default complementary filter initialization
 * - angle_x: 0.0f
 * - angle_y: 0.0f
 * - angle_z: 0.0f
 * - alpha: 0.975f
 */
#define MPU6050_COMPLT_FILTER_INIT()                                                    \
    {                                                                                   \
        .angle_x = 0.0f,                                                                \
        .angle_y = 0.0f,                                                                \
        .angle_z = 0.0f,                                                                \
        .alpha = 0.975f                                                                 \
    }


// ! MPU6050 Initialization

esp_err_t mpu6050_init(
    i2c_master_bus_handle_t *bus_handle, 
    i2c_master_dev_handle_t *dev_handle, 
    mpu6050_z_axis_tracker_t *z_tracker,
    float drift_bias,
    mpu6050_setup_t *setup);

esp_err_t mpu6050_deinit(
    i2c_master_bus_handle_t bus_handle,
    i2c_master_dev_handle_t dev_handle);

// ? AHRS Functions

static esp_err_t mpu6050_complementary_filter_update(
    mpu6050_complementary_filter_t *filter,
    int16_t accel_x,
    int16_t accel_y,
    int16_t accel_z,
    int16_t gyro_x,
    int16_t gyro_y,
    int16_t gyro_z,
    float dt,
    mpu6050_angle_data_t *angle_out,
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_z_axis_tracker_t *z_tracker);

static esp_err_t mpu6050_z_axis_tracker_calibrate(
    mpu6050_z_axis_tracker_t *tracker,
    i2c_master_dev_handle_t *dev_handle,
    uint16_t sample_count);

static esp_err_t mpu6050_z_axis_tracker_set_temp_compensation(
    mpu6050_z_axis_tracker_t *tracker,
    mpu6050_temp_compensation_t *temp_comp);

static esp_err_t mpu6050_temp_compensation_init(
    mpu6050_temp_compensation_t *comp,
    float ref_temp,
    float gyro_coeff,
    float accel_coeff);

static float mpu6050_apply_temp_compensation(
    mpu6050_temp_compensation_t *comp,
    i2c_master_dev_handle_t *dev_handle,
    float *gyro_x,
    float *gyro_y,
    float *gyro_z,
    float *accel_x,
    float *accel_y,
    float *accel_z);

esp_err_t mpu6050_read_accel(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_accel_data_t *accel_data);

esp_err_t mpu6050_read_gyro(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_gyro_data_t *gyro_data);

esp_err_t mpu6050_complementary_filter_init(
    mpu6050_complementary_filter_t *filter,
    float alpha);

float mpu6050_z_axis_tracker_update(
    mpu6050_z_axis_tracker_t *tracker,
    i2c_master_dev_handle_t *dev_handle,
    float dt);

int16_t mpu6050_get_raw_gyro_z(i2c_master_dev_handle_t *dev_handle);

float mpu6050_read_temperature(i2c_master_dev_handle_t *dev_handle);

esp_err_t mpu6050_z_axis_tracker_set_drift_rate(
    mpu6050_z_axis_tracker_t *tracker,
    float drift_rate);

esp_err_t mpu6050_complementary_filter_reset(mpu6050_complementary_filter_t *filter);

esp_err_t mpu6050_processed_angle_update(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_complementary_filter_t *filter,
    mpu6050_angle_data_t *angle_data,
    float dt,
    mpu6050_z_axis_tracker_t *z_tracker);

esp_err_t mpu6050_z_axis_tracker_reset(
    mpu6050_z_axis_tracker_t *tracker,
    i2c_master_dev_handle_t *dev_handle);

mpu6050_quaternion_t mpu6050_angle_to_quaternion(mpu6050_angle_data_t *angles);