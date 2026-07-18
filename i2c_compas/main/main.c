#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"          
#include "i2cdev.h"             
#include "qmc5883l.h"           

static const char *TAG = "QMC_MAG_PROJECT";

#define I2C_MASTER_SDA_IO  GPIO_NUM_41
#define I2C_MASTER_SCL_IO  GPIO_NUM_42
#define I2C_MASTER_PORT    I2C_NUM_0

// 15 секунд в микросекундах
#define CALIBRATION_DURATION_US (15ULL * 1000ULL * 1000ULL)

typedef struct {
    float xyz_max[3];
    float xyz_min[3];
} calib_t;

typedef struct {
    float scale[3];
    float offset[3];
} correct_t;

static qmc5883l_t dev = { 0 };

// ===========================================================================
// ШАГ 1: КОГДА ПОЛУЧИШЬ ЦИФРЫ ИЗ КОНСОЛИ, ПРОСТО ВСТАВЬ ИХ СЮДА:
// ===========================================================================
static correct_t correct = {
    .offset = {0.0f, 0.0f, 0.0f},  // Сюда впиши Offsets X, Y, Z
    .scale  = {1.0f, 1.0f, 1.0f}   // Сюда впиши Scales X, Y, Z
};

// Меняй на false, когда запишешь коэффициенты на постоянку, чтобы пропустить калибровку
static bool hardware_calibration_required = true; 

void apply_correction(qmc5883l_data_t *data) {
    data->x = (data->x - correct.offset[0]) * correct.scale[0];
    data->y = (data->y - correct.offset[1]) * correct.scale[1];
    data->z = (data->z - correct.offset[2]) * correct.scale[2];
}

void run_mag_calibration(void) {
    ESP_LOGW(TAG, "==================================================");
    ESP_LOGW(TAG, "--- CALIBRATION START! ROTATE SENSOR 360° IN ALL AXES ---");
    ESP_LOGW(TAG, "==================================================");

    calib_t calib;
    for (int i = 0; i < 3; i++) {
        calib.xyz_max[i] = -99999.0f;
        calib.xyz_min[i] =  99999.0f;
    }

    qmc5883l_data_t raw_data;
    uint64_t start_time = esp_timer_get_time();
    uint64_t last_print_time = 0;

    while (esp_timer_get_time() - start_time < CALIBRATION_DURATION_US) {
        if (qmc5883l_get_data(&dev, &raw_data) == ESP_OK) {
            float current_xyz[3] = { raw_data.x, raw_data.y, raw_data.z };

            for (int i = 0; i < 3; i++) {
                if (current_xyz[i] > calib.xyz_max[i]) calib.xyz_max[i] = current_xyz[i];
                if (current_xyz[i] < calib.xyz_min[i]) calib.xyz_min[i] = current_xyz[i];
            }
            
            // Выводим логи без перегрузки UART — раз в 500 мс
            uint64_t now = esp_timer_get_time();
            if (now - last_print_time >= 500000) { 
                ESP_LOGI(TAG, "Calibrating... Min:[%.1f, %.1f, %.1f] | Max:[%.1f, %.1f, %.1f]", 
                         calib.xyz_min[0], calib.xyz_min[1], calib.xyz_min[2],
                         calib.xyz_max[0], calib.xyz_max[1], calib.xyz_max[2]);
                last_print_time = now;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20)); // Частота выборки 50Гц
    }

    // Расчет смещения (Hard-Iron)
    for (int i = 0; i < 3; i++) {
        correct.offset[i] = (calib.xyz_max[i] + calib.xyz_min[i]) / 2.0f;
    }

    // Расчет масштаба (Soft-Iron)
    float delta_x = calib.xyz_max[0] - calib.xyz_min[0];
    float delta_y = calib.xyz_max[1] - calib.xyz_min[1];
    float delta_z = calib.xyz_max[2] - calib.xyz_min[2];
    float avg_delta = (delta_x + delta_y + delta_z) / 3.0f;

    correct.scale[0] = (delta_x > 0.001f) ? (avg_delta / delta_x) : 1.0f;
    correct.scale[1] = (delta_y > 0.001f) ? (avg_delta / delta_y) : 1.0f;
    correct.scale[2] = (delta_z > 0.001f) ? (avg_delta / delta_z) : 1.0f;

    ESP_LOGW(TAG, "==================================================");
    ESP_LOGW(TAG, "--- CALIBRATION COMPLETE! COPY THESE VALUES: ---");
    ESP_LOGE(TAG, "Offsets: X=%.2f | Y=%.2f | Z=%.2f", correct.offset[0], correct.offset[1], correct.offset[2]);
    ESP_LOGE(TAG, "Scales:  X=%.2f | Y=%.2f | Z=%.2f", correct.scale[0], correct.scale[1], correct.scale[2]);
    ESP_LOGW(TAG, "==================================================");
    
    // Делаем паузу, чтобы успеть прочитать и скопировать данные из монитора порта
    vTaskDelay(pdMS_TO_TICKS(5000)); 
}

void app_main(void)
{
    ESP_ERROR_CHECK(i2cdev_init());

    // Используем адрес 0x2C, как в твоем исходном файле
    ESP_ERROR_CHECK(qmc5883l_init_desc(&dev, 0x2C, I2C_MASTER_PORT, I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO));
    ESP_ERROR_CHECK(qmc5883l_set_config(&dev, QMC5883L_DR_100, QMC5883L_OSR_512, QMC5883L_RNG_2));
    ESP_ERROR_CHECK(qmc5883l_set_mode(&dev, QMC5883L_MODE_CONTINUOUS));

    ESP_LOGI(TAG, "QMC5883L Sensor base initialized.");

    // ===========================================================================
    // ШАГ 2: КОГДА ФЛАГhardware_calibration_required СТАНЕТ false, МЫ ПРОПУСТИМ ЭТОТ БЛОК
    // ===========================================================================
    if (hardware_calibration_required) {
        run_mag_calibration();
    }

    qmc5883l_data_t data;

    while (1) {
        if (qmc5883l_get_data(&dev, &data) == ESP_OK) {
            
            // Коррекция работает всегда (или по дефолтным 0.0 и 1.0, или по твоим зашитым коэффициентам)
            apply_correction(&data);

            ESP_LOGI(TAG, "MAG (mG) -> X: %.2f | Y: %.2f | Z: %.2f", data.x, data.y, data.z);
        } else {
            ESP_LOGE(TAG, "Failed to read data from magnetometer");
        }

        vTaskDelay(pdMS_TO_TICKS(200)); // Для вывода в режиме полета/теста 5 Гц вполне достаточно
    }
}