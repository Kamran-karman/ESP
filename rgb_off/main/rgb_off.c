#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "esp_log.h"

static const char *TAG = "RGB_OFF";

// === НАСТРОЙКИ (прямо в коде) ===
// !!! ВАЖНО: Укажите правильный GPIO-пин для вашей платы !!!
// 1. Для плат ESP32-S3-DevKitC-1 версии v1.0 используйте GPIO 48.
// 2. Для плат версии v1.1 или ESP32-S3-DevKitC-1U используйте GPIO 38.[reference:1]
// 3. Если вы используете другую плату, уточните пин в её документации.
#define BLINK_GPIO          48
#define LED_STRIP_NUM_LEDS  1
// ==============================

void app_main(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);
    ESP_LOGI(TAG, "Начинаем инициализацию LED...");

    // 1. Настройка LED-ленты (общая конфигурация)
    led_strip_config_t strip_config = {
        .strip_gpio_num = BLINK_GPIO,
        .max_leds = LED_STRIP_NUM_LEDS,
        .led_model = LED_MODEL_WS2812,          // Модель светодиода
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB, // Порядок цветов GRB для WS2812
        .flags = {
            .invert_out = false,                // Не инвертировать выходной сигнал
        }
    };

    // 2. Конфигурация RMT-драйвера (особенно важно для ESP32-S3 в IDF 5.5)
    led_strip_rmt_config_t rmt_config = {
        .clk_src = RMT_CLK_SRC_DEFAULT,         // Использовать источник тактов по умолчанию
        .resolution_hz = 10 * 1000 * 1000,      // 10MHz (10 МГц) — стандартное разрешение
        .mem_block_symbols = 64,                // Размер памяти RMT-канала
        .flags = {
            .with_dma = true,                   // Рекомендуем включить DMA для ESP32-S3
        }
    };

    // 3. Дескриптор устройства
    led_strip_handle_t led_strip;

    // 4. Создание нового RMT-устройства
    esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &led_strip);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ошибка инициализации led_strip! (%s)", esp_err_to_name(ret));
        return;
    }
    ESP_LOGI(TAG, "LED-лента инициализирована.");

    // 5. Выключение LED: отправляем команду очистки (все цвета в 0)
    ESP_LOGI(TAG, "Выключение RGB-светодиода...");
    ret = led_strip_clear(led_strip);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Ошибка при выключении LED! (%s)", esp_err_to_name(ret));
    } else {
        ESP_LOGI(TAG, "RGB-светодиод успешно выключен.");
    }

    // 6. Освобождение ресурсов (опционально, так как приложение больше ничего не делает)
    ESP_ERROR_CHECK(led_strip_del(led_strip));
}