#include <stdio.h>
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/projdefs.h"
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_system.h>

static const char *TAG = "I2C_SCANNER";

#define I2C_MASTER_NUM      I2C_NUM_0
#define I2C_MASTER_SDA_IO  	42
#define I2C_MASTER_SCL_IO   41
#define I2C_MASTER_FREQ_HZ  400000  // 400 кГц — хорошая скорость для начала

void i2c_scanner(i2c_master_bus_handle_t bus_handle) {
    printf("     0  1  2  3  4  5  6  7  8  9  a  b  c  d  e  f\n");
    for (int i = 0; i < 128; i+=16) {
        printf("%02x: ", i);
        for (int j = 0; j < 16; j++) {
            fflush(stdout);
            esp_err_t ret = i2c_master_probe(bus_handle, (i + j), 500 / portTICK_PERIOD_MS);
            if (ret == ESP_OK) {
                printf("%02x ", i + j);
            } else {
                printf("-- ");
            }
        }
        printf("\n");
    }
}

void app_main(void) {
    // Инициализация I2C шины
    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags = {
            .enable_internal_pullup = true, // Включаем внутреннюю подтяжку
        },
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &bus_handle));

    while (1) {
        i2c_scanner(bus_handle);
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}