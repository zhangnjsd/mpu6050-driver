/**
 * @file mpu6050.c
 * @author Shizuku
 * @brief MPU6050 I2C Driver
 * @version 0.2
 */

#include "mpu6050.h"
#include <stdio.h>
#include <math.h>

static mpu6050_temp_compensation_t temp_comp;

// * I2C Register Functions

static esp_err_t mpu6050_register_read(
    i2c_master_dev_handle_t *dev_handle, 
    uint8_t reg_addr, 
    uint8_t *data, 
    size_t len)
{
    return i2c_master_transmit_receive(
        *dev_handle, 
        &reg_addr, 
        1, 
        data, 
        len, 
        I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
}

static esp_err_t mpu6050_register_write_byte(
    i2c_master_dev_handle_t *dev_handle, 
    uint8_t reg_addr, 
    uint8_t data)
{
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_transmit(
        *dev_handle, 
        write_buf, 
        sizeof(write_buf), 
        I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
}

// * MPU6050 Initialization / Deinitialization

/**
 * @brief Initialize MPU6050 I2C communication and sensor configuration
 * @param bus_handle Pointer to store the I2C master bus handle
 * @param dev_handle Pointer to store the I2C master device handle
 * @param z_tracker Pointer to Z-axis tracker structure
 * @param drift_bias Z-axis drift rate compensation (degrees/second)
 * @param setup Pointer to MPU6050 setup configuration structure
 * @return esp_err_t ESP_OK on success, or I2C communication errors
 * 
 * This function creates an I2C master bus, adds the MPU6050 device,
 * and initializes sensor registers according to the setup configuration.
 */
esp_err_t mpu6050_init(
    i2c_master_bus_handle_t *bus_handle, 
    i2c_master_dev_handle_t *dev_handle, 
    mpu6050_z_axis_tracker_t *z_tracker,
    float drift_bias,
    mpu6050_setup_t *setup)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, bus_handle));

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_SENSOR_ADDR,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(*bus_handle, &dev_config, dev_handle));

    vTaskDelay(pdMS_TO_TICKS(20));

    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_REG_PWR_MGMT_1, setup->power_mgmt));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_SMPLRT_DIV_REG, setup->smplrt_div));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_CONFIG_REG, setup->dlpf_cfg));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_ACCEL_CONFIG, setup->accel_fs_sel));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_GYRO_CONFIG, setup->gyro_fs_sel));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_INT_ENABLE, setup->int_enable));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_FIFO_EN_REG, setup->fifo_enable));
    ESP_ERROR_CHECK(mpu6050_register_write_byte(dev_handle, MPU6050_USER_CTRL, setup->user_ctrl));

    // Initialize temperature compensation (Gyro: 2.0 LSB/°C, Accel: 0.5 LSB/°C)
    mpu6050_temp_compensation_init(&temp_comp, 25.0f, 2.0f, 0.5f);
    
    // Read initial temperature
    float init_temp = mpu6050_read_temperature(dev_handle);
    ESP_LOGI(TAG, "Initial temperature: %.2f°C", init_temp);
    
    // Associate temperature compensation with tracker
    mpu6050_z_axis_tracker_set_temp_compensation(z_tracker, &temp_comp);
    
    mpu6050_z_axis_tracker_reset(z_tracker, dev_handle);
    
    // Set drift rate compensation (in °/s)
    mpu6050_z_axis_tracker_set_drift_rate(z_tracker, drift_bias);
    ESP_LOGI(TAG, "Z-axis drift rate set to: %x.2f °/s", drift_bias);

    return ESP_OK;
}

/**
 * @brief Deinitialize MPU6050 I2C communication and clean up resources
 * @param bus_handle I2C master bus handle to be deleted
 * @param dev_handle I2C master device handle to be removed
 * @return ESP_OK on success, ESP_ERR_* on failure
 * 
 * This function removes the MPU6050 device from the I2C bus and deletes the bus.
 */
esp_err_t mpu6050_deinit(
    i2c_master_bus_handle_t bus_handle,
    i2c_master_dev_handle_t dev_handle)
{
    esp_err_t ret;
    
    ret = i2c_master_bus_rm_device(dev_handle);
    if (ret != ESP_OK) return ret;
    
    ret = i2c_del_master_bus(bus_handle);
    
    return ret;
}

// * Raw Sensor Data Reading (Internal Helper Functions)

static esp_err_t mpu6050_read_accel_xyz(
    i2c_master_dev_handle_t *dev_handle, 
    int16_t *accel_x,
    int16_t *accel_y,
    int16_t *accel_z)
{
    uint8_t data[6];
    esp_err_t ret = mpu6050_register_read(dev_handle, MPU6050_ACCEL_XOUT_H, data, 6);
    if (ret == ESP_OK) {
        if (accel_x != NULL)
            *accel_x = (int16_t)(data[0] << 8) | data[1];
        if (accel_y != NULL)
            *accel_y = (int16_t)(data[2] << 8) | data[3];
        if (accel_z != NULL)
            *accel_z = (int16_t)(data[4] << 8) | data[5];
    }
    return ret;
}

/**
 * @brief Read raw accelerometer data for all three axes (raw values)
 * @param dev_handle I2C device handle for MPU6050
 * @param accel_data Pointer to store the normalized accelerometer data
 * @return ESP_OK on success, or I2C communication errors
 */
esp_err_t mpu6050_read_accel(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_accel_data_t *accel_data)
{
    if (dev_handle == NULL || accel_data == NULL)
        return ESP_ERR_INVALID_ARG;
    
    int16_t x, y, z;
    esp_err_t ret = mpu6050_read_accel_xyz(dev_handle, &x, &y, &z);
    if (ret != ESP_OK) return ret;
    
    // Normalization with ±8g (default)
    float accel_scale = 4096.0f;
    accel_data->x = (float)x / accel_scale;
    accel_data->y = (float)y / accel_scale;
    accel_data->z = (float)z / accel_scale;
    
    return ESP_OK;
}

static esp_err_t mpu6050_read_gyro_xyz(
    i2c_master_dev_handle_t *dev_handle, 
    int16_t *gyro_x,
    int16_t *gyro_y,
    int16_t *gyro_z)
{
    uint8_t data[6];
    esp_err_t ret = mpu6050_register_read(dev_handle, MPU6050_GYRO_XOUT_H, data, 6);
    if (ret == ESP_OK) {
        if (gyro_x != NULL)
            *gyro_x = (int16_t)(data[0] << 8) | data[1];
        if (gyro_y != NULL)
            *gyro_y = (int16_t)(data[2] << 8) | data[3];
        if (gyro_z != NULL)
            *gyro_z = (int16_t)(data[4] << 8) | data[5];
    }
    return ret;
}

/**
 * @brief Read raw gyroscope data for all three axes (raw values)
 * @param dev_handle I2C device handle for MPU6050
 * @param gyro_data Pointer to store the normalized gyroscope data
 * @return ESP_OK on success, or I2C communication errors
 */
esp_err_t mpu6050_read_gyro(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_gyro_data_t *gyro_data)
{
    if (dev_handle == NULL || gyro_data == NULL)
        return ESP_ERR_INVALID_ARG;
    
    int16_t x, y, z;
    esp_err_t ret = mpu6050_read_gyro_xyz(dev_handle, &x, &y, &z);
    if (ret != ESP_OK) return ret;
    
    // Normalization with ±2000°/s (default)
    float gyro_scale = 16.4f;
    gyro_data->x = (float)x / gyro_scale;
    gyro_data->y = (float)y / gyro_scale;
    gyro_data->z = (float)z / gyro_scale;
    
    return ESP_OK;
}

// * Angle Calculation Functions

static void mpu6050_accel_to_angle(
    int16_t accel_x,
    int16_t accel_y,
    int16_t accel_z,
    float *pitch,
    float *roll)
{
    // Calculate acceleration magnitudes
    float ax = (float)accel_x;
    float ay = (float)accel_y;
    float az = (float)accel_z;
    
    // Calculate angles from accelerometer using atan2
    // Pitch: rotation around Y axis
    *pitch = atan2(ax, sqrt(ay * ay + az * az)) * 57.2957795f;  // Convert rad to degrees
    
    // Roll: rotation around X axis
    *roll = atan2(ay, sqrt(ax * ax + az * az)) * 57.2957795f;   // Convert rad to degrees
}

/**
 * @brief Initialize complementary filter for angle calculation
 * @param filter Pointer to complementary filter context
 * @param alpha Filter coefficient (0.0~1.0, typically 0.98)
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if parameters are invalid
 */
esp_err_t mpu6050_complementary_filter_init(
    mpu6050_complementary_filter_t *filter,
    float alpha)
{
    if (filter == NULL || alpha < 0.0f || alpha > 1.0f)
        return ESP_ERR_INVALID_ARG;
    
    filter->angle_x = 0.0f;
    filter->angle_y = 0.0f;
    filter->angle_z = 0.0f;
    filter->alpha = alpha;
    
    return ESP_OK;
}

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
    mpu6050_z_axis_tracker_t *z_tracker)
{
    if (filter == NULL || angle_out == NULL || dt <= 0)
        return ESP_ERR_INVALID_ARG;
    
    // Gyroscope scale factor (±2000°/s default)
    const float gyro_scale = 16.4f;
    
    // Convert raw gyroscope data to degrees per second
    float gyro_x_deg_s = (float)gyro_x / gyro_scale;
    float gyro_y_deg_s = (float)gyro_y / gyro_scale;
    // float gyro_z_deg_s = (float)gyro_z / gyro_scale;
    
    // Step 1: Integrate gyroscope data (dead reckoning)
    float angle_x_gyro = filter->angle_x + gyro_x_deg_s * dt;
    float angle_y_gyro = filter->angle_y + gyro_y_deg_s * dt;
    
    // Step 2: Calculate pitch and roll from raw accelerometer data
    float accel_pitch, accel_roll;
    mpu6050_accel_to_angle(accel_x, accel_y, accel_z, &accel_pitch, &accel_roll);
    
    // Step 3: Complementary filter fusion
    // Trust gyroscope more (alpha closer to 1.0) for dynamic motion
    // Trust accelerometer (1-alpha) for long-term drift correction
    filter->angle_x = filter->alpha * angle_x_gyro + (1.0f - filter->alpha) * accel_roll;
    filter->angle_y = filter->alpha * angle_y_gyro + (1.0f - filter->alpha) * accel_pitch;
    filter->angle_z = mpu6050_z_axis_tracker_update(z_tracker, dev_handle, dt);
    
    // Copy to output
    angle_out->x = filter->angle_x;
    angle_out->y = filter->angle_y;
    angle_out->z = filter->angle_z;
    
    return ESP_OK;
}

/**
 * @brief Reset complementary filter angles to zero
 * @param filter Pointer to complementary filter context
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if pointer is NULL
 */
esp_err_t mpu6050_complementary_filter_reset(mpu6050_complementary_filter_t *filter)
{
    if (filter == NULL)
        return ESP_ERR_INVALID_ARG;
    
    filter->angle_x = 0.0f;
    filter->angle_y = 0.0f;
    filter->angle_z = 0.0f;
    
    return ESP_OK;
}

/**
 * @brief High-level function to read sensor data and update angles
 * @param dev_handle I2C device handle for MPU6050
 * @param filter Pointer to complementary filter context
 * @param angle_data Pointer to store the calculated angle data
 * @param dt Time interval since last update (seconds)
 * @param z_tracker Pointer to Z-axis tracker structure
 * @return ESP_OK on success, or I2C communication errors
 */
esp_err_t mpu6050_processed_angle_update(
    i2c_master_dev_handle_t *dev_handle,
    mpu6050_complementary_filter_t *filter,
    mpu6050_angle_data_t *angle_data,
    float dt,
    mpu6050_z_axis_tracker_t *z_tracker)
{
    int16_t accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z;

    mpu6050_read_accel_xyz(dev_handle, &accel_x, &accel_y, &accel_z);
    mpu6050_read_gyro_xyz(dev_handle, &gyro_x, &gyro_y, &gyro_z);

    mpu6050_complementary_filter_update(
        filter,
        accel_x, accel_y, accel_z,
        gyro_x, gyro_y, gyro_z,
        dt,
        angle_data,
        dev_handle,
        z_tracker
    );

    return ESP_OK;
}

// * Z-Axis Tracker Functions

/**
 * @brief Initialize Z-axis angle tracker and reset recording
 * @param tracker Pointer to Z-axis tracker structure
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if pointer is NULL
 * 
 * This function initializes the Z-axis tracker by setting accumulated angle to zero.
 * Call this before starting to record Z-axis changes.
 */
esp_err_t mpu6050_z_axis_tracker_reset(
    mpu6050_z_axis_tracker_t *tracker,
    i2c_master_dev_handle_t *dev_handle)
{
    if (tracker == NULL)
        return ESP_ERR_INVALID_ARG;
    
    tracker->z_angle = 0.0f;
    tracker->last_time_ms = 0;
    tracker->last_correction_time_ms = 0;
    tracker->last_corrected_z_angle = 0.0f;
    // Don't reset the offset, drift_rate, or temp_comp - they are calibration data

    // Calibrate Z-axis gyroscope offset (device must be stationary)
    ESP_LOGI(TAG, "Calibrating Z-axis gyroscope offset... (keep device still for some seconds)");
    esp_err_t cal_ret = mpu6050_z_axis_tracker_calibrate(tracker, dev_handle, 10000);
    if (cal_ret == ESP_OK) {
        ESP_LOGI(TAG, "Z-axis calibration completed! Offset: %d", tracker->z_gyro_offset);
    } else {
        ESP_LOGE(TAG, "Z-axis calibration failed!");
    }

    return ESP_OK;
}

static esp_err_t mpu6050_z_axis_tracker_calibrate(
    mpu6050_z_axis_tracker_t *tracker,
    i2c_master_dev_handle_t *dev_handle,
    uint16_t sample_count)
{
    if (tracker == NULL || dev_handle == NULL || sample_count == 0)
        return ESP_ERR_INVALID_ARG;
    
    int32_t sum = 0;
    
    // Collect multiple samples and average them
    for (uint16_t i = 0; i < sample_count; i++) {
        int16_t gyro_z = 0;
        esp_err_t ret = mpu6050_read_gyro_xyz(dev_handle, NULL, NULL, &gyro_z);
        if (ret != ESP_OK)
            return ret;
        
        sum += gyro_z;
        vTaskDelay(pdMS_TO_TICKS(1));  // Small delay between samples
    }
    
    // Store the average as the offset
    tracker->z_gyro_offset = (int16_t)(sum / sample_count);
    tracker->z_drift_rate = 0.0f;  // Reset drift rate on calibration
    
    return ESP_OK;
}

/**
 * @brief Set Z-axis gyroscope drift rate for dynamic compensation
 * @param tracker Pointer to Z-axis tracker structure
 * @param drift_rate Drift rate in degrees per second (e.g., -0.06 to compensate for -0.06°/s drift)
 * @return ESP_OK on success, ESP_ERR_INVALID_ARG if pointer is NULL
 * 
 * This function sets a linear drift rate that will be subtracted from the accumulated angle.
 * Use this to compensate for residual temperature drift after calibration.
 * Example: if angle increases by -0.06° per second when stationary, set drift_rate = -0.06
 */
esp_err_t mpu6050_z_axis_tracker_set_drift_rate(
    mpu6050_z_axis_tracker_t *tracker,
    float drift_rate)
{
    if (tracker == NULL)
        return ESP_ERR_INVALID_ARG;
    
    tracker->z_drift_rate = drift_rate;
    
    return ESP_OK;
}

static esp_err_t mpu6050_z_axis_tracker_set_temp_compensation(
    mpu6050_z_axis_tracker_t *tracker,
    mpu6050_temp_compensation_t *temp_comp)
{
    if (tracker == NULL)
        return ESP_ERR_INVALID_ARG;
    
    tracker->temp_comp = temp_comp;
    
    return ESP_OK;
}

/**
 * @brief Update Z-axis tracker with raw gyroscope data and get angle change
 * @param tracker Pointer to Z-axis tracker structure
 * @param dev_handle I2C device handle for reading gyroscope data
 * @param dt Time interval since last update (seconds)
 * @return The accumulated Z-axis angle change from last reset (degrees)
 *         Returns the angle change directly without needing to query a structure
 * 
 * This function reads raw gyroscope Z-axis data and calculates angle accumulation.
 * Call this in the main loop to get rapid Z-axis angle changes.
 * Algorithm: z_angle += gyro_z / 16.4 * dt
 * 
 * Features:
 * - Automatic correction for small angle changes (< 0.1°) within 1-second intervals
 * - Records the last correction time and angle value
 * - Resets correction tracking every 1 second
 */
float mpu6050_z_axis_tracker_update(
    mpu6050_z_axis_tracker_t *tracker,
    i2c_master_dev_handle_t *dev_handle,
    float dt)
{
    if (tracker == NULL || dev_handle == NULL || dt <= 0)
        return 0.0f;
    
    // Gyroscope scale factor (±2000°/s default)
    const float gyro_scale = 16.4f;
    
    // Read raw Z-axis gyroscope data
    int16_t gyro_z = 0;
    esp_err_t ret = mpu6050_read_gyro_xyz(dev_handle, NULL, NULL, &gyro_z);
    if (ret != ESP_OK)
        return tracker->z_angle;  // Return last known value on error
    
    // Apply temperature compensation if available
    float gyro_z_temp = (float)gyro_z;
    if (tracker->temp_comp != NULL) {
        mpu6050_apply_temp_compensation(
            tracker->temp_comp,
            dev_handle,
            NULL, NULL, &gyro_z_temp,  // Only compensate Z-axis
            NULL, NULL, NULL       // No accelerometer compensation here
        );
    }
    
    // Apply zero offset calibration
    int16_t gyro_z_corrected = (int16_t)gyro_z_temp - tracker->z_gyro_offset;
    
    // Convert raw gyroscope data to degrees per second
    float gyro_z_deg_s = (float)gyro_z_corrected / gyro_scale;
    
    // Apply drift rate compensation (subtract drift from measured rate)
    float gyro_z_compensated = gyro_z_deg_s - tracker->z_drift_rate;
    
    // Accumulate Z-axis angle: angle += angular_velocity * delta_time
    tracker->z_angle += gyro_z_compensated * dt;
    
    // Get current timestamp in milliseconds
    uint32_t current_time_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    
    // Initialize correction time on first call
    if (tracker->last_correction_time_ms == 0) {
        tracker->last_correction_time_ms = current_time_ms;
        tracker->last_corrected_z_angle = tracker->z_angle;
    }
    
    // Calculate time elapsed since last correction check
    uint32_t time_elapsed_ms = current_time_ms - tracker->last_correction_time_ms;
    
    // Check if 1 second (1000 ms) has elapsed
    if (time_elapsed_ms >= 1000) {
        // Calculate angle change over the past 1 second
        float angle_change = fabsf(tracker->z_angle - tracker->last_corrected_z_angle);
        
        // If angle change is less than 0.8°, automatically erase it (auto-correction)
        if (angle_change < 0.8f) {
            ESP_LOGI(TAG, "Z-axis auto-correction: small change detected (%.4f°), resetting to last value", angle_change);
            tracker->z_angle = tracker->last_corrected_z_angle;
        } else {
            ESP_LOGI(TAG, "Z-axis angle change over 1s: %.4f° (drift correction period reset)", angle_change);
        }
        
        // Reset correction tracking for next 1-second interval
        tracker->last_correction_time_ms = current_time_ms;
        tracker->last_corrected_z_angle = tracker->z_angle;
    }
    
    return tracker->z_angle;
}

/**
 * @brief Get raw gyroscope Z-axis reading for debugging/calibration
 * @param dev_handle I2C device handle for MPU6050
 * @return Raw Z-axis gyroscope value (int16_t)
 * 
 * This function returns the raw gyroscope reading without any processing.
 * Use this for debugging and calibration purposes.
 */
int16_t mpu6050_get_raw_gyro_z(i2c_master_dev_handle_t *dev_handle)
{
    if (dev_handle == NULL)
        return 0;
    
    int16_t gyro_z = 0;
    mpu6050_read_gyro_xyz(dev_handle, NULL, NULL, &gyro_z);
    
    return gyro_z;
}

// * Temperature Compensation Functions

/**
 * @brief Read MPU6050 internal temperature sensor
 * @param dev_handle I2C device handle for MPU6050
 * @return Temperature in degrees Celsius (float)
 *         Returns 0.0 if read fails
 * 
 * MPU6050 temperature formula: Temp(°C) = (TEMP_OUT / 340) + 36.53
 * where TEMP_OUT is the raw 16-bit signed temperature value
 */
float mpu6050_read_temperature(i2c_master_dev_handle_t *dev_handle)
{
    if (dev_handle == NULL)
        return 0.0f;
    
    uint8_t data[2];
    esp_err_t ret = mpu6050_register_read(dev_handle, MPU6050_TEMP_OUT_H, data, 2);
    if (ret != ESP_OK)
        return 0.0f;
    
    // Combine two bytes into 16-bit signed integer
    int16_t temp_raw = (int16_t)((data[0] << 8) | data[1]);
    
    // MPU6050 temperature calculation: Temp(°C) = (TEMP_OUT / 340) + 36.53
    float temperature = (float)temp_raw / 340.0f + 36.53f;
    
    return temperature;
}

static esp_err_t mpu6050_temp_compensation_init(
    mpu6050_temp_compensation_t *comp,
    float ref_temp,
    float gyro_coeff,
    float accel_coeff)
{
    if (comp == NULL)
        return ESP_ERR_INVALID_ARG;
    
    comp->temp_ref = ref_temp;
    comp->gyro_temp_coeff = gyro_coeff;
    comp->accel_temp_coeff = accel_coeff;
    
    return ESP_OK;
}

static float mpu6050_apply_temp_compensation(
    mpu6050_temp_compensation_t *comp,
    i2c_master_dev_handle_t *dev_handle,
    float *gyro_x,
    float *gyro_y,
    float *gyro_z,
    float *accel_x,
    float *accel_y,
    float *accel_z)
{
    if (comp == NULL || dev_handle == NULL)
        return 0.0f;
    
    // Read current temperature
    float current_temp = mpu6050_read_temperature(dev_handle);
    
    // Calculate temperature difference from reference
    float temp_diff = current_temp - comp->temp_ref;
    
    // Calculate compensation values (in LSB units)
    float gyro_compensation = temp_diff * comp->gyro_temp_coeff;
    float accel_compensation = temp_diff * comp->accel_temp_coeff;
    
    // Apply compensation to gyroscope data
    if (gyro_x != NULL)
        *gyro_x -= (float)gyro_compensation;
    if (gyro_y != NULL)
        *gyro_y -= (float)gyro_compensation;
    if (gyro_z != NULL)
        *gyro_z -= (float)gyro_compensation;
    
    // Apply compensation to accelerometer data
    if (accel_x != NULL)
        *accel_x -= (float)accel_compensation;
    if (accel_y != NULL)
        *accel_y -= (float)accel_compensation;
    if (accel_z != NULL)
        *accel_z -= (float)accel_compensation;
    
    return current_temp;
}

// * Quaternion Conversion Functions

/**
 * @brief Convert Euler angles to quaternion representation
 * @param angles Pointer to angle data structure (in degrees)
 * @return A new quaternion structure representing the orientation
 * 
 * This function converts Euler angles (pitch, roll, yaw) in degrees to a quaternion.
 * Conversion order: Pitch (X-axis) -> Roll (Y-axis) -> Yaw (Z-axis)
 * 
 * Quaternion formula using half-angles:
 * - Pitch: rot_x = (pitch_deg / 2) * π / 180
 * - Roll: rot_y = (roll_deg / 2) * π / 180
 * - Yaw: rot_z = (yaw_deg / 2) * π / 180
 * 
 * Then combined as: q = qz * qy * qx
 * Final: q = (w, x, y, z)
 */
mpu6050_quaternion_t mpu6050_angle_to_quaternion(mpu6050_angle_data_t *angles)
{
    mpu6050_quaternion_t q = {1.0f, 0.0f, 0.0f, 0.0f};  // Default identity quaternion
    
    if (angles == NULL) {
        ESP_LOGW(TAG, "Null angle pointer in mpu6050_angle_to_quaternion()");
        return q;
    }
    
    // Convert degrees to radians and apply half-angle
    float pitch_rad = (angles->x * 0.5f) * M_PI / 180.0f;   // X-axis rotation (degrees to radians, halved)
    float roll_rad = (angles->y * 0.5f) * M_PI / 180.0f;    // Y-axis rotation (degrees to radians, halved)
    float yaw_rad = (angles->z * 0.5f) * M_PI / 180.0f;     // Z-axis rotation (degrees to radians, halved)
    
    // Pre-calculate sine and cosine for all angles (optimization)
    float cos_pitch = cosf(pitch_rad);
    float sin_pitch = sinf(pitch_rad);
    float cos_roll = cosf(roll_rad);
    float sin_roll = sinf(roll_rad);
    float cos_yaw = cosf(yaw_rad);
    float sin_yaw = sinf(yaw_rad);
    
    // Combined quaternion multiplication: q = qz * qy * qx
    // This follows ZYX Euler angle convention (Yaw-Pitch-Roll order)
    q.w = cos_yaw * cos_roll * cos_pitch + sin_yaw * sin_roll * sin_pitch;
    q.x = cos_yaw * cos_roll * sin_pitch - sin_yaw * sin_roll * cos_pitch;
    q.y = cos_yaw * sin_roll * cos_pitch + sin_yaw * cos_roll * sin_pitch;
    q.z = sin_yaw * cos_roll * cos_pitch - cos_yaw * sin_roll * sin_pitch;
    
    ESP_LOGD(TAG, "Quaternion from angles (%.2f°, %.2f°, %.2f°): q=%.4f + %.4fi + %.4fj + %.4fk",
             angles->x, angles->y, angles->z, q.w, q.x, q.y, q.z);
    
    return q;
}