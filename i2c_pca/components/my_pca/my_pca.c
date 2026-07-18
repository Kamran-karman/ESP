#include "my_pca.h"
#include "pca9685.h"
#include "esp_log.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include <stdlib.h>

static const char *TAG = "my_pca";


static float cur_angle = 0.0;

static uint16_t d_cycle(float x) {
	float val = (420.0/180) * x + 90;
	return (uint16_t)val;
}

void my_pca_init(i2c_dev_t *dev) {
	memset(dev, 0, sizeof(i2c_dev_t));
	
	ESP_ERROR_CHECK(pca9685_init_desc(dev, PCA9685_ADDR_BASE, 0, 41, 42));
    ESP_ERROR_CHECK(pca9685_init(dev));
    ESP_ERROR_CHECK(pca9685_restart(dev));
    
	uint16_t freq;
    ESP_ERROR_CHECK(pca9685_set_pwm_frequency(dev, SERVOS_FREQ));
    ESP_ERROR_CHECK(pca9685_get_pwm_frequency(dev, &freq));

	vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "Freq %dHz, real %d", SERVOS_FREQ, freq);
}

void my_pca_set_zero_angle(i2c_dev_t *dev) {
	for(uint8_t i = 0; i < 12; i++) {
		ESP_ERROR_CHECK(pca9685_set_pwm_value(dev, i, d_cycle(180.0)));
	}
	cur_angle = 180;
}

void my_pca_set_angle_now(i2c_dev_t *dev, float angle, uint8_t n, uint8_t a, uint8_t group_id) {
	cur_angle = angle;
	//ESP_LOGI(TAG, "Cur Angle %.2f", angle);
	if (group_id == 0) {
		for(uint8_t i = 0; i < n; i += a) {
			ESP_ERROR_CHECK(pca9685_set_pwm_value(dev, i, d_cycle(angle)));
		}	
	} else {
		for(uint8_t i = 6; i < 6 + n; i += a) {
			ESP_ERROR_CHECK(pca9685_set_pwm_value(dev, i, d_cycle(angle)));
		}
	}
	
}

void my_pca_set_angle_slow(i2c_dev_t *dev, float end_angle, uint8_t speed, uint8_t n, uint8_t a, uint8_t group_id) {
	float vector = 0.5;
	if (cur_angle > end_angle) { 
		vector = -0.5; 
	}
	while((cur_angle < end_angle && vector > 0) || (cur_angle > end_angle && vector < 0)) {
		cur_angle += vector;
		if (vector > 0) {
			cur_angle = (cur_angle < end_angle) ? cur_angle : end_angle;
		} else {
			cur_angle = (cur_angle > end_angle) ? cur_angle : end_angle;
		}
		float buf_angle = cur_angle;
		my_pca_set_angle_now(dev, cur_angle, n, a, group_id);
		cur_angle = buf_angle;
		vTaskDelay(pdMS_TO_TICKS(speed));
	}
	
}

float my_pca_get_cur_angle() {
	return cur_angle;
}




