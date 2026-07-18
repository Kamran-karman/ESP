#include <stdio.h>
#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/projdefs.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "mpu9250.h"
#include "driver_mpu9250.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"

#define TAG "COMPASS"
#define PI 3.14159265358979323846

// Конфигурация пинов
#define I2C_SDA_GPIO      GPIO_NUM_5
#define I2C_SCL_GPIO      GPIO_NUM_4
#define CALIBRATION_BUTTON_GPIO GPIO_NUM_0 // 808
#define DEBOUNCE_DELAY_MS 50

static mpu9250_handle_t mpu9250_hdl;

// Структура для калибровочных данных
typedef struct {
    float mag_offset[3];
    float mag_scale[3];
    uint32_t calibration_time; //808
} calibration_data_t;

// Глобальные переменные
static calibration_data_t cal_data = { // 808
    .mag_offset = {0, 0, 0},
    .mag_scale = {1.0, 1.0, 1.0},
    .calibration_time = 0
};

static bool calibration_mode = true; // 808

/**
 * @brief Инициализация NVS
 */
esp_err_t compass_nvs_init(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

/**
 * @brief Сохранение калибровочных данных
 */
esp_err_t compass_save_calibration(const calibration_data_t *data) { // 808
    nvs_handle_t handle;
    esp_err_t err = nvs_open("compass", NVS_READWRITE, &handle);
    if (err != ESP_OK) return err;
    
    err = nvs_set_blob(handle, "calibration", data, sizeof(calibration_data_t));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

/**
 * @brief Загрузка калибровочных данных
 */
esp_err_t compass_load_calibration(calibration_data_t *data) { // 808
    nvs_handle_t handle;
    esp_err_t err = nvs_open("compass", NVS_READONLY, &handle);
    if (err != ESP_OK) return err;
    
    size_t size = sizeof(calibration_data_t);
    err = nvs_get_blob(handle, "calibration", data, &size);
    nvs_close(handle);
    return err;
}

/**
 * @brief Вычисление углов наклона
 */
void compass_calculate_tilt(const float accel[3], float *pitch, float *roll) {
    *pitch = atan2f(accel[1], sqrtf(accel[0] * accel[0] + accel[2] * accel[2]));
    *roll = atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));
}

/**
 * @brief Процедура калибровки магнитометра
 */
void compass_calibration_procedure(void) { // 808
    ESP_LOGI(TAG, "=== BEGIN CALIBR ===");
    ESP_LOGI(TAG, "Rotate in X, Y and Z on 30 sec");
    
    int16_t mag_min[3] = {32767, 32767, 32767};
    int16_t mag_max[3] = {-32768, -32768, -32768};
    int samples = 0;
    int64_t start_time = esp_timer_get_time();
    
    while ((esp_timer_get_time() - start_time) < 30000000) {
        int16_t mag_raw[3];
        float mag_calibrated[3];
        
        if (mpu9250_mag_read(&mpu9250_hdl, mag_raw, mag_calibrated) == 0) {
            for (int i = 0; i < 3; i++) {
                if (mag_raw[i] < mag_min[i]) mag_min[i] = mag_raw[i];
                if (mag_raw[i] > mag_max[i]) mag_max[i] = mag_raw[i];
            }
            samples++;
        }
        
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // Прогресс каждые 5 секунд
        if (samples % 50 == 0) {
            int elapsed = (int)((esp_timer_get_time() - start_time) / 1000000);
            ESP_LOGI(TAG, "Прогресс: %d/%d сек", elapsed, 30);
        }
    }
    
    // Расчет калибровочных коэффициентов
    for (int i = 0; i < 3; i++) {
        cal_data.mag_offset[i] = (mag_max[i] + mag_min[i]) / 2.0f;
        cal_data.mag_scale[i] = 1.0f / ((mag_max[i] - mag_min[i]) / 2.0f);
    }
    
    // Нормализация масштабных коэффициентов
    float avg_scale = (cal_data.mag_scale[0] + cal_data.mag_scale[1] + cal_data.mag_scale[2]) / 3.0f;
    for (int i = 0; i < 3; i++) {
        cal_data.mag_scale[i] /= avg_scale;
    }
    
    cal_data.calibration_time = (uint32_t)(esp_timer_get_time() / 1000000);
    
    // Сохранение калибровки
    if (compass_save_calibration(&cal_data) == ESP_OK) {
        ESP_LOGI(TAG, "Calibr save");
    } else {
        ESP_LOGE(TAG, "Error save calibr");
    }
    
    ESP_LOGI(TAG, "Calibr ready. Obrazci: %d", samples);
    ESP_LOGI(TAG, "Offset: X=%.1f, Y=%.1f, Z=%.1f", 
             cal_data.mag_offset[0], cal_data.mag_offset[1], cal_data.mag_offset[2]);
    ESP_LOGI(TAG, "Scale: X=%.3f, Y=%.3f, Z=%.3f", 
             cal_data.mag_scale[0], cal_data.mag_scale[1], cal_data.mag_scale[2]);
    ESP_LOGI(TAG, "=== CALIBR END ===");
}

/**
 * @brief Инициализация MPU9250
 */
esp_err_t compass_mpu9250_init(void) {
    i2c_master_bus_config_t i2c_bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .flags.enable_internal_pullup = true,
        .glitch_ignore_cnt = 9,
    };
    
    i2c_device_config_t i2c_dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = 0x68,
        .scl_speed_hz = 400000,
    };

    ESP_LOGI(TAG, "Init MPU9250...");
    esp_err_t ret = mpu9250_init_i2c(&mpu9250_hdl, &i2c_bus_config, &i2c_dev_config);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error init MPU9250");
        return ret;
    }

    // Инициализация магнитометра
    ESP_LOGI(TAG, "Init magnitomer");
    ret = mpu9250_mag_init(&mpu9250_hdl);
    if (ret != 0) {
        ESP_LOGE(TAG, "Error init magnitomer");
        return ESP_FAIL;
    }

    // Настройка магнитометра
    ret = mpu9250_mag_set_mode(&mpu9250_hdl, MPU9250_MAGNETOMETER_MODE_CONTINUOUS2);
    if (ret != 0) {
        ESP_LOGE(TAG, "Error type magnitomer");
        mpu9250_mag_deinit(&mpu9250_hdl);
        return ESP_FAIL;
    }

    ret = mpu9250_mag_set_bits(&mpu9250_hdl, MPU9250_MAGNETOMETER_BITS_16);
    if (ret != 0) {
        ESP_LOGE(TAG, "Error razresheniya magnitomer");
        mpu9250_mag_deinit(&mpu9250_hdl);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "MPU9250 init!");
    return ESP_OK;
}


/**
 * @brief Основная задача компаса
 */
void compass_main_task(void *pvParameters) { // 808
    ESP_LOGI(TAG, "Compass is work");
    
    // Загрузка калибровочных данных
    if (compass_load_calibration(&cal_data) == ESP_OK) {
        ESP_LOGI(TAG, "Calibr date download");
    } else {
        ESP_LOGW(TAG, "Calibr date not download");
    }
    
    while (1) {
        // Проверка режима калибровки
        if (calibration_mode) {
            compass_calibration_procedure(); // 808
            calibration_mode = false;
            continue;
        }
        else {return;}
    }
}

/**
 * @brief Главная функция приложения
 */
void app_main(void) {
    ESP_LOGI(TAG, "=== BEGIN ESP32-S3 ===");
    
    // Инициализация NVS
    if (compass_nvs_init() != ESP_OK) {
        ESP_LOGE(TAG, "Error init NVS");
        return;
    }
    
    // Инициализация MPU9250
    if (compass_mpu9250_init() != ESP_OK) {
        ESP_LOGE(TAG, "Error init compass");
        return;
    }
    
    ESP_LOGD(TAG, "Attention: 3 seconds");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGD(TAG, "Attention: 2 seconds");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGD(TAG, "Attention: 1 seconds");
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGD(TAG, "Attention: GO!!!\n\n");
    
    // Создание основной задачи
    xTaskCreate(compass_main_task, "compass_main", 8192, NULL, 5, NULL);
    
    ESP_LOGI(TAG, "System is ready");
    ESP_LOGI(TAG, "- Gorizont");
}