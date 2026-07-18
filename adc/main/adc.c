#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

static const char *TAG = "ADC_TIMER";

// Параметры ADC
#define ADC_UNIT            ADC_UNIT_1
#define ADC_CHANNEL         ADC_CHANNEL_2          // GPIO3
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define ADC_BITWIDTH        ADC_BITWIDTH_12
#define TIMER_PERIOD_MS     500                     // 500 мс

// Параметры усреднения
#define N_SAMPLES           4                      // Количество выборок для усреднения

static adc_oneshot_unit_handle_t adc_handle = NULL;
static adc_cali_handle_t cali_handle = NULL;
static esp_timer_handle_t periodic_timer = NULL;

// Кольцевой буфер для скользящего среднего
static int raw_buffer[N_SAMPLES] = {0};
static int buffer_index = 0;
static int sample_count = 0;        // Счётчик для заполнения буфера вначале

static void timer_callback(void *arg);

// Инициализация ADC
static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t init_config = {
        .unit_id = ADC_UNIT,
        .clk_src = ADC_DIGI_CLK_SRC_DEFAULT,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config, &adc_handle));

    adc_oneshot_chan_cfg_t chan_config = {
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_CHANNEL, &chan_config));

    ESP_LOGI(TAG, "ADC1 channel %d initialized (GPIO3)", ADC_CHANNEL);
}

// Инициализация калибровки (Curve Fitting для ESP32-S3)
static void adc_calibration_init(void)
{
    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT,
        .chan = ADC_CHANNEL,
        .atten = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_config, &cali_handle));
    ESP_LOGI(TAG, "ADC Curve Fitting calibration initialized");
}

// Чтение сырого значения с ADC и добавление в буфер
static void read_and_buffer_adc(void)
{
    int raw = 0;
    ESP_ERROR_CHECK(adc_oneshot_read(adc_handle, ADC_CHANNEL, &raw));

    raw_buffer[buffer_index] = raw;
    buffer_index = (buffer_index + 1) % N_SAMPLES;
    if (sample_count < N_SAMPLES) {
        sample_count++;
    }
}

// Вычисление среднего арифметического по буферу
static int get_average_raw(void)
{
    if (sample_count == 0) return 0;

    int64_t sum = 0;
    int n = (sample_count < N_SAMPLES) ? sample_count : N_SAMPLES;
    for (int i = 0; i < n; i++) {
        sum += raw_buffer[i];
    }
    return (int)(sum / n);
}

// Callback таймера: читаем, усредняем и выводим
static void timer_callback(void *arg)
{
    // 1. Считываем новое значение и добавляем в буфер
    read_and_buffer_adc();

    // 2. Получаем усреднённое сырое значение
    int avg_raw = get_average_raw();

    // 3. Конвертируем в напряжение (если калибровка включена)
    if (cali_handle != NULL) {
        int voltage_mv = 0;
        ESP_ERROR_CHECK(adc_cali_raw_to_voltage(cali_handle, avg_raw, &voltage_mv));
        ESP_LOGI(TAG, "Avg raw: %4d, Voltage: %4d mV", avg_raw, voltage_mv);
    } else {
        ESP_LOGI(TAG, "Avg raw: %4d", avg_raw);
    }
}

// Инициализация периодического таймера
static void timer_init(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = &timer_callback,
        .name = "adc_timer"
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &periodic_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, TIMER_PERIOD_MS * 1000));
    ESP_LOGI(TAG, "Periodic timer started (period = %d ms), averaging over %d samples", 
             TIMER_PERIOD_MS, N_SAMPLES);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ADC1 channel 2 reader with averaging");

    adc_init();
    adc_calibration_init();
    timer_init();

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}