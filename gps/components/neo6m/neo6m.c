#include "neo6m.h"
#include <stdio.h>
#include <stdbool.h>
#include <sys/_intsup.h>
#include <unistd.h>
#include "driver/uart.h"
#include "esp_err.h"
#include "hal/uart_types.h"
#include "portmacro.h"
#include "esp_log.h"
#include "string.h"

static char GPS_BUF[BUFFER]; 
static const char *TAG = "GPS_MODULE";

bool gps_auto_baudrate(void) {
    const int baud_rates[] = {
		9600, 115200, 57600, 38400, 19200, 
    	300, 600, 1200, 2400, 4800, 
    	14400, 28800
    };
    const int num_rates = sizeof(baud_rates) / sizeof(baud_rates[0]);
    
    char test_buf[64] = {0};
    
    for (long i = 1; i <= 38400; i++) {
        ESP_LOGI(TAG, "Trying baud rate: %d", baud_rates[i]);
        
        // Переконфигурируем UART с новой скоростью
        uart_set_baudrate(UART_NUM_1, baud_rates[i]);
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // Пытаемся прочитать данные
        int len = uart_read_bytes(UART_NUM_1, test_buf, sizeof(test_buf) - 1, pdMS_TO_TICKS(500));
        if (len > 0) {
            test_buf[len] = '\0';
            
            // Проверяем, есть ли валидные NMEA данные
            if (strchr(test_buf, '$') != NULL) {
                ESP_LOGI(TAG, "Found valid baud rate: %d", i);
                ESP_LOGI(TAG, "Sample data: %.40s", test_buf);
                return true;
            }
        }
        
        // Очищаем буфер UART перед следующей попыткой
        uart_flush(UART_NUM_1);
    }
    
    return false;
}

void gps_start(void)
{   
    const uart_port_t uart_num = UART_NUM_1;
    uart_config_t uart_config = {
        .baud_rate = 9600,  // Начальная скорость
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    ESP_ERROR_CHECK(uart_param_config(uart_num, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(uart_num, 17, 18, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    ESP_ERROR_CHECK(uart_driver_install(uart_num, BUFFER, 0, 0, NULL, 0));
    
    // Автоматическое определение скорости
    /*if (!gps_auto_baudrate()) {
        ESP_LOGE(TAG, "Failed to detect GPS baud rate!");
    }*/
}

void gps_read_data(void)
{ 
    memset(GPS_BUF, 0, BUFFER);
    int len = uart_read_bytes(UART_NUM_1, GPS_BUF, BUFFER - 1, pdMS_TO_TICKS(100)); // Добавляем таймаут
    if (len > 0) {
        GPS_BUF[len] = '\0'; // Гарантируем нуль-терминацию
    }
}

bool gps_has_data(void) {
    return (GPS_BUF[0] != '\0');
}

bool gps_get_lat_long(char *latitude, char *longitude)
{
    /*if (GPS_BUF[0] == '\0') {
        return false; // Данные не прочитаны
    }*/

    const char *start = strstr(GPS_BUF, "$GPGGA");
    if (start != NULL) {
        char lat[12], lon[12];
        if (sscanf(start, "$GPGGA,%*f,%11[^,],%*c,%11[^,],%*c", lat, lon) == 2) {
            strncpy(latitude, lat, 11);
            strncpy(longitude, lon, 11);
            latitude[11] = '\0';
            longitude[11] = '\0';
            return true;
        }
    }
    return false;
}

bool gps_get_time(char *time_str)
{


    const char *start = strstr(GPS_BUF, "$GPRMC");
    if (start != NULL) {
        char time[12];
        if (sscanf(start, "$GPRMC,%10[^,]", time) == 1) {
            strncpy(time_str, time, 11);
            time_str[11] = '\0';
            return true;
        }
    }
    return false;
}

bool gps_get_speed_course(float *speed_kmh, float *course_deg)
{


    bool success = false;
    
    // Парсим скорость из GPVTG
    const char *vtg_start = strstr(GPS_BUF, "$GPVTG");
    if (vtg_start != NULL) {
        float speed_knots;
        if (sscanf(vtg_start, "$GPVTG,%*f,T,%*f,M,%f,N", &speed_knots) == 1) {
            *speed_kmh = speed_knots * 1.852f; // Конвертируем узлы в км/ч
            success = true;
        }
    }
    
    // Парсим курс из GPVTG или GPRMC
    const char *rmc_start = strstr(GPS_BUF, "$GPRMC");
    if (rmc_start != NULL) {
        if (sscanf(rmc_start, "$GPRMC,%*f,%*c,%*f,%*c,%*f,%*c,%*f,%f", course_deg) == 1) {
            success = true;
        }
    }
    
    // Если курс не нашли в GPRMC, ищем в GPVTG
    if (!success && vtg_start != NULL) {
        if (sscanf(vtg_start, "$GPVTG,%f,T", course_deg) == 1) {
            success = true;
        }
    }
    
    return success;
}