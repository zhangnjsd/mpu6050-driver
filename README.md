# MPU6050 I2C Driver for ESP32 | ESP32 MPU6050 I2C 驱动

[English](#english) | [中文](#chinese)

---

## <a id="english"></a>English

### Overview

This is a comprehensive **MPU6050 I2C driver** for ESP32 microcontrollers, providing full support for reading accelerometer, gyroscope data, and calculating 3D orientation angles using complementary filtering and quaternion representation.

**MPU6050** is a 6-axis inertial measurement unit (IMU) that combines:
- 3-axis Accelerometer (±2g to ±16g range selectable)
- 3-axis Gyroscope (±250°/s to ±2000°/s range selectable)
- Internal temperature sensor

### Key Features

✨ **Complete Sensor Support**
- Read accelerometer and gyroscope raw data
- Configurable full-scale ranges for both sensors
- Temperature sensor reading and compensation
- FIFO buffer support

🎯 **Advanced Filtering & Processing**
- **Complementary Filter**: Combines accelerometer and gyroscope data for accurate angle calculation
- **Z-axis Tracker**: Specialized tracking for yaw angle with auto-correction
- **Temperature Compensation**: Automatic drift correction based on temperature changes
- **Quaternion Support**: Convert Euler angles to quaternion representation for 3D graphics

⚙️ **Easy Configuration**
- Customizable I2C bus and GPIO pins via `menuconfig`
- Multiple sampling rate and filter options
- Drift bias calibration
- Simple initialization and deinitialization

### Hardware Requirements

- **ESP32** development board (or ESP32-S3, ESP32-C3, etc.)
- **MPU6050** sensor module
- I2C pull-up resistors (typically 4.7kΩ) - **internal pull-ups are enabled by default**

### Pin Assignment

| Component | SDA Pin | SCL Pin |
|-----------|---------|---------|
| ESP32 I2C Master | `I2C_MASTER_SDA` | `I2C_MASTER_SCL` |
| MPU6050 | SDA | SCL |

**Default pins can be configured via `idf.py menuconfig`**

### Quick Start

#### 1. Hardware Connection

```
MPU6050          ESP32
VCC      ----→  3.3V
GND      ----→  GND
SDA      ----→  GPIO21 (default)
SCL      ----→  GPIO22 (default)
```

#### 2. Configuration

```bash
idf.py menuconfig
# Navigate to: Example Configuration
# Set I2C_MASTER_SDA and I2C_MASTER_SCL pins
```

#### 3. Build and Flash

```bash
idf.py -p PORT flash monitor
```

(To exit the serial monitor, type ``Ctrl-]``.)

#### 4. Initialize MPU6050

```c
#include "mpu6050.h"

void app_main(void) {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    mpu6050_setup_t setup = MPU6050_SETUP_DEFAULT();
    mpu6050_z_axis_tracker_t z_tracker;

    // Initialize with 0.0°/s drift compensation
    mpu6050_init(&bus_handle, &dev_handle, &z_tracker, 0.0f, &setup);
    
    ESP_LOGI(TAG, "MPU6050 initialized successfully");

    vTaskDelay(pdMS_TO_TICKS(500));

    // Main loop - read data every 10ms (100Hz)
    while (1) {
        mpu6050_accel_data_t accel;
        mpu6050_gyro_data_t gyro;

        mpu6050_read_accel(&dev_handle, &accel);
        mpu6050_read_gyro(&dev_handle, &gyro);

        printf("Accel: X=%.2fg, Y=%.2fg, Z=%.2fg\n", accel.x, accel.y, accel.z);
        printf("Gyro: X=%.2f°/s, Y=%.2f°/s, Z=%.2f°/s\n", 
               gyro.x, gyro.y, gyro.z);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

#### 5. Calculate 3D Angles

```c
#include "mpu6050.h"

void app_main(void) {
    // ... initialization code ...

    mpu6050_complementary_filter_t filter = MPU6050_COMPLT_FILTER_INIT();
    mpu6050_angle_data_t angles;
    mpu6050_z_axis_tracker_t z_tracker;

    while (1) {
        // Update angles using complementary filter (10ms sample period)
        mpu6050_processed_angle_update(
            &dev_handle,
            &filter,
            &angles,
            0.01f,  // 10ms in seconds
            &z_tracker
        );

        // Convert to quaternion for 3D graphics
        mpu6050_quaternion_t q = mpu6050_angle_to_quaternion(&angles);

        printf("Euler Angles: Pitch=%.2f°, Roll=%.2f°, Yaw=%.2f°\n",
               angles.x, angles.y, angles.z);
        printf("Quaternion: w=%.4f, x=%.4f, y=%.4f, z=%.4f\n",
               q.w, q.x, q.y, q.z);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

### API Reference

#### Core Functions

**`mpu6050_init()`** - Initialize MPU6050 and I2C bus
```c
esp_err_t mpu6050_init(
    i2c_master_bus_handle_t *bus_handle,
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_z_axis_tracker_t *z_tracker,
    float drift_bias,
    mpu6050_setup_t *setup);
```

**`mpu6050_read_accel()`** - Read accelerometer data
```c
esp_err_t mpu6050_read_accel(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_accel_data_t *accel_data);
```

**`mpu6050_read_gyro()`** - Read gyroscope data
```c
esp_err_t mpu6050_read_gyro(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_gyro_data_t *gyro_data);
```

**`mpu6050_processed_angle_update()`** - Calculate 3D angles with filtering
```c
esp_err_t mpu6050_processed_angle_update(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_complementary_filter_t *filter,
    mpu6050_angle_data_t *angle_data,
    float dt,
    mpu6050_z_axis_tracker_t *z_tracker);
```

**`mpu6050_angle_to_quaternion()`** - Convert Euler angles to quaternion
```c
mpu6050_quaternion_t mpu6050_angle_to_quaternion(mpu6050_angle_data_t *angles);
```

### Data Structures

- **`mpu6050_accel_data_t`** - Accelerometer readings (g)
- **`mpu6050_gyro_data_t`** - Gyroscope readings (°/s)
- **`mpu6050_angle_data_t`** - Calculated Euler angles (degrees)
- **`mpu6050_quaternion_t`** - Quaternion representation (w, x, y, z)
- **`mpu6050_z_axis_tracker_t`** - Z-axis tracking state with calibration data

### Troubleshooting

| Issue | Solution |
|-------|----------|
| WHO_AM_I read fails | Check I2C connection, verify GPIO pins in menuconfig |
| Inaccurate angles | Calibrate Z-axis gyroscope offset, check sampling rate |
| Angle drift over time | Increase complementary filter alpha value (closer to 1.0) |
| Temperature dependent drift | Ensure device is powered for at least 30 seconds before use |

### Example Output

```
I (328) example: I2C initialized successfully
I (338) example: WHO_AM_I = 104
I (348) mpu6050: Z-axis calibration completed! Offset: -125
Accel: X=0.02g, Y=0.05g, Z=1.00g
Gyro: X=0.12°/s, Y=-0.18°/s, Z=0.05°/s
Euler Angles: Pitch=2.45°, Roll=3.21°, Yaw=0.00°
Quaternion: w=0.9978, x=0.0211, y=0.0281, z=0.0001
```

---

## <a id="chinese"></a>中文

### 概述

这是一个适用于 ESP32 微控制器的**完整 MPU6050 I2C 驱动程序**，提供完整支持来读取加速度计和陀螺仪数据，并使用互补滤波和四元数表示法计算3D方向角。

**MPU6050** 是一个6轴惯性测量单元(IMU)，结合了:
- 3轴加速度计 (可选范围 ±2g 到 ±16g)
- 3轴陀螺仪 (可选范围 ±250°/s 到 ±2000°/s)
- 内置温度传感器

### 主要特性

✨ **完整传感器支持**
- 读取加速度计和陀螺仪原始数据
- 可配置的全量程范围
- 温度传感器读取和补偿
- FIFO缓冲区支持

🎯 **高级滤波和处理**
- **互补滤波器**: 结合加速度计和陀螺仪数据以计算精确的角度
- **Z轴追踪器**: 专用的偏航角追踪，具有自动校正功能
- **温度补偿**: 根据温度变化自动进行漂移校正
- **四元数支持**: 将欧拉角转换为四元数表示（用于3D图形）

⚙️ **轻松配置**
- 通过 `menuconfig` 自定义I2C总线和GPIO引脚
- 多种采样率和滤波选项
- 漂移偏置校准
- 简单的初始化和反初始化

### 硬件要求

- **ESP32** 开发板 (或 ESP32-S3, ESP32-C3 等)
- **MPU6050** 传感器模块
- I2C 上拉电阻 (通常 4.7kΩ) - **默认启用内部上拉**

### 引脚分配

| 组件 | SDA 引脚 | SCL 引脚 |
|------|---------|---------|
| ESP32 I2C主机 | `I2C_MASTER_SDA` | `I2C_MASTER_SCL` |
| MPU6050 | SDA | SCL |

**默认引脚可通过 `idf.py menuconfig` 配置**

### 快速开始

#### 1. 硬件连接

```
MPU6050          ESP32
VCC      ----→  3.3V
GND      ----→  GND
SDA      ----→  GPIO21 (默认)
SCL      ----→  GPIO22 (默认)
```

#### 2. 配置

```bash
idf.py menuconfig
# 导航到: Example Configuration
# 设置 I2C_MASTER_SDA 和 I2C_MASTER_SCL 引脚
```

#### 3. 编译和烧录

```bash
idf.py -p PORT flash monitor
```

(按 ``Ctrl-]`` 退出串口监视器)

#### 4. 初始化 MPU6050

```c
#include "mpu6050.h"

void app_main(void) {
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    mpu6050_setup_t setup = MPU6050_SETUP_DEFAULT();
    mpu6050_z_axis_tracker_t z_tracker;

    // 使用 0.0°/s 漂移补偿初始化
    mpu6050_init(&bus_handle, &dev_handle, &z_tracker, 0.0f, &setup);
    
    ESP_LOGI(TAG, "MPU6050 初始化成功");

    vTaskDelay(pdMS_TO_TICKS(500));

    // 主循环 - 每10ms读取一次数据 (100Hz)
    while (1) {
        mpu6050_accel_data_t accel;
        mpu6050_gyro_data_t gyro;

        mpu6050_read_accel(&dev_handle, &accel);
        mpu6050_read_gyro(&dev_handle, &gyro);

        printf("加速度: X=%.2fg, Y=%.2fg, Z=%.2fg\n", accel.x, accel.y, accel.z);
        printf("陀螺仪: X=%.2f°/s, Y=%.2f°/s, Z=%.2f°/s\n", 
               gyro.x, gyro.y, gyro.z);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

#### 5. 计算3D角度

```c
#include "mpu6050.h"

void app_main(void) {
    // ... 初始化代码 ...

    mpu6050_complementary_filter_t filter = MPU6050_COMPLT_FILTER_INIT();
    mpu6050_angle_data_t angles;
    mpu6050_z_axis_tracker_t z_tracker;

    while (1) {
        // 使用互补滤波器更新角度 (10ms采样周期)
        mpu6050_processed_angle_update(
            &dev_handle,
            &filter,
            &angles,
            0.01f,  // 10ms换算为秒
            &z_tracker
        );

        // 转换为四元数用于3D图形
        mpu6050_quaternion_t q = mpu6050_angle_to_quaternion(&angles);

        printf("欧拉角: 俯仰=%.2f°, 滚转=%.2f°, 偏航=%.2f°\n",
               angles.x, angles.y, angles.z);
        printf("四元数: w=%.4f, x=%.4f, y=%.4f, z=%.4f\n",
               q.w, q.x, q.y, q.z);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}
```

### API 参考

#### 核心函数

**`mpu6050_init()`** - 初始化 MPU6050 和 I2C总线
```c
esp_err_t mpu6050_init(
    i2c_master_bus_handle_t *bus_handle,
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_z_axis_tracker_t *z_tracker,
    float drift_bias,
    mpu6050_setup_t *setup);
```

**`mpu6050_read_accel()`** - 读取加速度计数据
```c
esp_err_t mpu6050_read_accel(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_accel_data_t *accel_data);
```

**`mpu6050_read_gyro()`** - 读取陀螺仪数据
```c
esp_err_t mpu6050_read_gyro(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_gyro_data_t *gyro_data);
```

**`mpu6050_processed_angle_update()`** - 通过滤波计算3D角度
```c
esp_err_t mpu6050_processed_angle_update(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_complementary_filter_t *filter,
    mpu6050_angle_data_t *angle_data,
    float dt,
    mpu6050_z_axis_tracker_t *z_tracker);
```

**`mpu6050_angle_to_quaternion()`** - 将欧拉角转换为四元数
```c
mpu6050_quaternion_t mpu6050_angle_to_quaternion(mpu6050_angle_data_t *angles);
```

### 数据结构

- **`mpu6050_accel_data_t`** - 加速度计读数 (g)
- **`mpu6050_gyro_data_t`** - 陀螺仪读数 (°/s)
- **`mpu6050_angle_data_t`** - 计算的欧拉角 (度)
- **`mpu6050_quaternion_t`** - 四元数表示 (w, x, y, z)
- **`mpu6050_z_axis_tracker_t`** - Z轴跟踪状态和校准数据

### 故障排除

| 问题 | 解决方案 |
|------|---------|
| WHO_AM_I 读取失败 | 检查I2C连接，验证 menuconfig 中的GPIO引脚 |
| 角度不准确 | 校准Z轴陀螺仪偏移，检查采样率 |
| 长期角度漂移 | 增加互补滤波器 alpha 值（更接近1.0） |
| 温度依赖漂移 | 确保设备使用前至少通电30秒 |

### 示例输出

```
I (328) example: I2C初始化成功
I (338) example: WHO_AM_I = 104
I (348) mpu6050: Z轴校准完成! 偏移: -125
加速度: X=0.02g, Y=0.05g, Z=1.00g
陀螺仪: X=0.12°/s, Y=-0.18°/s, Z=0.05°/s
欧拉角: 俯仰=2.45°, 滚转=3.21°, 偏航=0.00°
四元数: w=0.9978, x=0.0211, y=0.0281, z=0.0001
```

### 许可证

本项目提供用于教育和个人使用。

### 参考资料

- [MPU-6050 数据手册](https://invensense.tdk.com/wp-content/uploads/2015/02/PS-MPU-9250A-01-v1.1.pdf)
- [ESP-IDF I2C 驱动文档](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/peripherals/i2c.html)

---

**Author**: Shizuku | **Version**: 0.2 | **Created**: 2025/10
