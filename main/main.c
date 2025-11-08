#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "driver/gpio.h"

#include "mpu6050.h"

#define SAMPLE_PERIOD_MS 10  // 10ms = 100Hz
#define SAMPLE_PERIOD_S (SAMPLE_PERIOD_MS / 1000.0f)

const float DRIFT_BIAS = 0.0f;  // °/s

void app_main(void)
{
    gpio_config_t button = {
        .pin_bit_mask = 1ULL << GPIO_NUM_6,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&button);

    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    mpu6050_setup_t setup = MPU6050_SETUP_DEFAULT();

    mpu6050_angle_data_t angle;
    mpu6050_complementary_filter_t filter = MPU6050_COMPLT_FILTER_INIT();

    mpu6050_z_axis_tracker_t z_tracker;

    mpu6050_quaternion_t q;
    
    mpu6050_init(&bus_handle, &dev_handle, &z_tracker, DRIFT_BIAS, &setup);
    ESP_LOGI(TAG, "MPU6050 initialized successfully");
    
    vTaskDelay(pdMS_TO_TICKS(500));  // Brief pause before starting

    /*
    while (1)
    {
        float z_angle = mpu6050_z_axis_tracker_update(&z_tracker, &dev_handle, SAMPLE_PERIOD_S);
        printf("Z-angle: %.2f°\n", z_angle);
        
        if (gpio_get_level(GPIO_NUM_6) == 0)
        {
            mpu6050_z_axis_tracker_reset(&z_tracker, &dev_handle);
            ESP_LOGI(TAG, "Z-axis tracker reset!");
        }
        
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
    */

    while (1)
    {
        mpu6050_processed_angle_update(
            &dev_handle,
            &filter,
            &angle,
            SAMPLE_PERIOD_MS / 1000.0f,
            &z_tracker
        );

        q = mpu6050_angle_to_quaternion(&angle);

        printf("%0.8f, %0.8f, %0.8f, %0.8f\n", q.w, q.x, q.y, q.z);

        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
    
}
