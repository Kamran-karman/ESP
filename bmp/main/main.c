#include "freertos/projdefs.h"
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_system.h>
#include <bmp280.h>
#include <string.h>
#include <math.h>
#include <esp_timer.h>

#ifndef APP_CPU_NUM
#define APP_CPU_NUM PRO_CPU_NUM
#endif

static const int C = 18400;
const float alpha = 0.003665;
float last_pressure = 0;

typedef struct {
	long timer;
	uint64_t lastTime;
} my_timer;

float get_height(float pressure, float t) {
	float h = C * (1 + alpha * t) * log10f(last_pressure / pressure);
	//last_pressure = pressure;
	return h;
}

/*my_timer time_average = {
	.timer = 500000,
	.lastTime = 0
};

float average() {
	if(esp_timer_get_time() - time_average.lastTime > time_average.timer) {
		
	}
}*/

void bmp280_test(void *pvParameters)
{
    bmp280_params_t params;
    bmp280_init_default_params(&params);
    bmp280_t dev;
    memset(&dev, 0, sizeof(bmp280_t));

    ESP_ERROR_CHECK(bmp280_init_desc(&dev, BMP280_I2C_ADDRESS_0, 0, 41, 42));
    ESP_ERROR_CHECK(bmp280_init(&dev, &params));

    //bool bme280p = dev.id == BME280_CHIP_ID;
    //printf("BMP280: found %s\n", bme280p ? "BME280" : "BMP280");

    float pressure, temperature, humidity;
    
 	my_timer time_average = {
		.timer = 500000,
		.lastTime = 0
	};
	
	float average_press = 0;
	float average_temp = 0;
	long s = 0;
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
	time_average.lastTime = esp_timer_get_time();

    while (1)
    {
        //vTaskDelay(pdMS_TO_TICKS(500));
        if (bmp280_read_float(&dev, &temperature, &pressure, &humidity) != ESP_OK)
        {
            printf("Temperature/pressure reading failed\n");
            continue;
        }

        
        if(esp_timer_get_time() - time_average.lastTime > time_average.timer) {
			time_average.lastTime = esp_timer_get_time();
			float h  = get_height(average_press / s, average_temp / s);
			average_press = average_temp = s = 0;
			printf("Pressure: %.2f Pa, Temperature: %.2f C, Height: %.2f m \n", pressure, temperature, h);
		}
		else {
	        average_press += pressure;
			average_temp += temperature;
			s++;
		}
		//printf("FG\n");
		//printf("AvPr: %2.f, AvTe: %2.f, s: %ld \n", average_press, average_temp, s);
		

        /* float is used in printf(). you need non-default configuration in
         * sdkconfig for ESP8266, which is enabled by default for this
         * example. see sdkconfig.defaults.esp8266
         */
        
        
            
        //vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void app_main()
{
    ESP_ERROR_CHECK(i2cdev_init());
    xTaskCreatePinnedToCore(bmp280_test, "bmp280_test", configMINIMAL_STACK_SIZE * 8, NULL, 5, NULL, APP_CPU_NUM);
}

