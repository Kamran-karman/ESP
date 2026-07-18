#include <stdio.h>
#include "my_bmp.h"
#include <bmp280.h>
#include <math.h>
#include <esp_timer.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const int C = 18400;
static const float alpha = 0.003665;
static float last_pressure = 0;

static float average_press = 0;
static float average_temp = 0;
static long s = 0;

float height = 0;
static float average_h = 0;
static uint8_t s_h = 0;

static uint64_t lastTime = 0;
static const long timer = 1000000;
static uint64_t lastTimeH = 0;
static uint32_t timerH = 2000000;

static bmp280_t dev;

float my_bmp_get_height(float pressure, float t) {
	float h = C * (1 + alpha * t) * log10f(last_pressure / pressure);
	return h;
}

void my_bmp_init() {
	//ESP_ERROR_CHECK(i2cdev_init());
	bmp280_params_t params;
    bmp280_init_default_params(&params);
    memset(&dev, 0, sizeof(bmp280_t));

    ESP_ERROR_CHECK(bmp280_init_desc(&dev, BMP280_I2C_ADDRESS_0, 0, 41, 42));
    ESP_ERROR_CHECK(bmp280_init(&dev, &params));

    //bool bme280p = dev.id == BME280_CHIP_ID;
    //printf("BMP280: found %s\n", bme280p ? "BME280" : "BMP280");

    float pressure, temperature, humidity;
	
	int kol_vo = 30;
	uint8_t skip = 5;
	
	for(int i = 0; i < kol_vo + skip; i++) {
		if(i > skip - 1) {
			ESP_ERROR_CHECK(bmp280_read_float(&dev, &temperature, &pressure, &humidity));
			average_press += pressure;
		}
		vTaskDelay(pdMS_TO_TICKS(25));
	}
	last_pressure = average_press / kol_vo;
	printf("\n | %.2f | \n", last_pressure);
}

void my_bmp_update(float *pressure, float *temperature, float *humidity) {
	if (bmp280_read_float(&dev, temperature, pressure, humidity) != ESP_OK)
    {
        printf("Temperature/pressure reading failed\n");
        return;
    }
    
    if(esp_timer_get_time() - lastTime > timer) {
		lastTime = esp_timer_get_time();
		height = my_bmp_get_height(average_press / s, average_temp / s);
		average_press = average_temp = s = 0;
		//printf("Pressure: %.2f Pa, Temperature: %.2f C, Height: %2.f m \n", pressure, temperature, h);
	} else {
	    average_press += *pressure;
		average_temp += *temperature;
		s++;
	}
    
}
