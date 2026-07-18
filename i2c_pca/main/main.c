#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <unistd.h>
#include "esp_err.h"
#include "freertos/projdefs.h"
#include "string.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "i2cdev.h"
#include "pca9685.h"
#include "esp_timer.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "my_pca.h"

#define ADDR PCA9685_ADDR_BASE
#ifndef APP_CPU_NUM
#define APP_CPU_NUM PRO_CPU_NUM
#endif

#define PCA_CLK 25000000
#define SERVOS_FREQ 50

#define ADC_UNIT            ADC_UNIT_1
#define ADC_CHANNEL         ADC_CHANNEL_2          // GPIO3
#define ADC_ATTEN           ADC_ATTEN_DB_12
#define ADC_BITWIDTH        ADC_BITWIDTH_12
#define TIMER_PERIOD_MS     500                     // 500 мс

// Параметры усреднения
#define N_SAMPLES           5                     // Количество выборок для усреднения


const uint8_t osnServoPins[6] = {0, 1, 2, 3, 4, 5};
const uint8_t dopServoPins[6] = {6, 7, 8, 9, 10, 11};

static adc_oneshot_unit_handle_t adc_handle = NULL;
static esp_timer_handle_t periodic_timer = NULL;

// Кольцевой буфер для скользящего среднего
static int raw_buffer[N_SAMPLES] = {0};
static int buffer_index = 0;
static int sample_count = 0;        // Счётчик для заполнения буфера вначале

int adc = 0;

#define CYCLE (1/(1000/(float)SERVOS_FREQ))*100
float d_cycle(uint8_t x) {
	 return (x/(1000/(float)SERVOS_FREQ))*100;
}

static const char *TAG = "servos";

i2c_dev_t dev;


void osn_set(int x, uint8_t a, uint8_t n) {
	for(uint8_t i = n; i < 6; i += a) {
		ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, i, x));
	}	
}

void dop_set(int x, uint8_t a, uint8_t n) {
	for(uint8_t i = 6 + n; i < 12; i += a) {
		ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, i, x));
		//printf("%d", i);
	}	
}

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
    

    // 2. Получаем усреднённое сырое значение

    ESP_LOGI(TAG, "Avg raw: %4d", adc);
}

// Инициализация периодического таймера
static void timer_init(void)
{
    const esp_timer_create_args_t timer_args = {
        .callback = &timer_callback,
        .name = "adc_timer_print"
    };
    static esp_timer_handle_t timer_handle = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer_handle));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer_handle, TIMER_PERIOD_MS * 1000));
    ESP_LOGI(TAG, "Periodic timer started (period = %d ms), averaging over %d samples", 
             TIMER_PERIOD_MS, N_SAMPLES);
}

static void timer_adc_callback(void *arg) {
	read_and_buffer_adc();
	int *cur_adc = (int*)arg;
	*cur_adc = get_average_raw();
}


void app_main(void)
{
    memset(&dev, 0, sizeof(i2c_dev_t));
	ESP_ERROR_CHECK(i2cdev_init());
	
  	ESP_ERROR_CHECK(pca9685_init_desc(&dev, ADDR, 0, 41, 42));
    ESP_ERROR_CHECK(pca9685_init(&dev));
    ESP_ERROR_CHECK(pca9685_restart(&dev));
    
	uint16_t freq;
    ESP_ERROR_CHECK(pca9685_set_pwm_frequency(&dev, SERVOS_FREQ));
    ESP_ERROR_CHECK(pca9685_get_pwm_frequency(&dev, &freq));

    
    vTaskDelay(pdMS_TO_TICKS(1000));
    
    adc_init();
    //timer_init();
    
    
    const esp_timer_create_args_t timer_adc = {
        .callback = &timer_adc_callback,
        .name = "timer_adc",
        .arg = &adc,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_adc, &periodic_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, 4 * 1000));
    
    //printf("Set\n");
	vTaskDelay(pdMS_TO_TICKS(1000));

    
	int min = 90;
	int max = 510;
	int val = 420 / 180 * 150;
	int min_adc = 910;
	//ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, 0, val));
	//osn_set(max, 1, 0);
	//dop_set(max, 1, 0);
	my_pca_set_begin_angle(&dev);
    while (true) {
		/*osn_set(520, 1, 0);
    	dop_set(600, 1, 0);*/
    	
    	
		//osn_set(val, 1, 0);
		//dop_set(min, 1, 0);
		my_pca_set_angle_slow(&dev, 65, 30, MY_PCA_ALL_UNITS, 6, 0, 0);
		//ESP_LOGI(TAG, "Freq %dHz, real %d", SERVOS_FREQ, freq);
		ESP_LOGI(TAG, "ONE");
		ESP_LOGI(TAG, "Cur Angle %.2f", my_pca_get_cur_angle(0));
		//ESP_LOGI(TAG, "1");
		vTaskDelay(pdMS_TO_TICKS(10000));
		my_pca_set_angle_slow(&dev, 180, 30, MY_PCA_ALL_UNITS, 6, 0, 0);
		//osn_set(max, 1, 0);
		//dop_set(max, 1, 0);
		ESP_LOGI(TAG, "TWO");
		ESP_LOGI(TAG, "Cur Angle %.2f", my_pca_get_cur_angle(0));
		//ESP_LOGI(TAG, "2");
		vTaskDelay(pdMS_TO_TICKS(2500));
		
		/*vTaskDelay(pdMS_TO_TICKS(1000));
		for(uint8_t i = 0; i < 6; i ++) {
			ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, i, val));
		}
		printf("%d \n", val);
		vTaskDelay(pdMS_TO_TICKS(1000));
		for(uint8_t i = 0; i < 6; i ++) {
			ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, i,  s));
		}
		printf("%d \n", s);*/
		
		
		/*osn_set(155, 1, 0);
		printf("155\n");// 30
		vTaskDelay(pdMS_TO_TICKS(2000));
		osn_set(226, 1, 0);
		printf("226\n"); // 60
		vTaskDelay(pdMS_TO_TICKS(2000));
		osn_set(297, 1, 0);
		printf("297\n"); // 90
		vTaskDelay(pdMS_TO_TICKS(2000));
		osn_set(368, 1, 0);
		printf("368\n"); // 120
		vTaskDelay(pdMS_TO_TICKS(2000));
		osn_set(439, 1, 0);
		printf("439\n");  // 150
		vTaskDelay(pdMS_TO_TICKS(2000));
		osn_set(510, 1, 0);
		printf("510\n"); // 180
		vTaskDelay(pdMS_TO_TICKS(2000));
		osn_set(84, 1, 0);
		printf("84\n"); // 0
		vTaskDelay(pdMS_TO_TICKS(2000));*/
		
		/*vTaskDelay(pdMS_TO_TICKS(10000));
		printf("0\n");
		osn_set(226, 1, 0); // 60
		vTaskDelay(pdMS_TO_TICKS(5000));
		printf("1\n");
		dop_set(84, 1, 0); // 0
		vTaskDelay(pdMS_TO_TICKS(5000));
		printf("2\n");
		osn_set(344, 2,1); //110
		vTaskDelay(pdMS_TO_TICKS(5000));
		for(int i = 85; i <= 226; i++) { //90
			dop_set(i, 1, 0);
			vTaskDelay(pdMS_TO_TICKS(5));
		}	
		printf("3\n");	
		vTaskDelay(pdMS_TO_TICKS(5000));
		printf("4.1\n");
		dop_set(84, 2, 0); // 0
		vTaskDelay(pdMS_TO_TICKS(200));
		printf("4.2\n");
		osn_set(439, 2, 0); // 150
		vTaskDelay(pdMS_TO_TICKS(5000));
		printf("5\n");
		dop_set(297, 2, 0); // 135
		vTaskDelay(pdMS_TO_TICKS(5000));
		printf("6.1\n");
		dop_set(84, 2, 1); //0
		vTaskDelay(pdMS_TO_TICKS(200));
		printf("6.2\n");
		osn_set(439, 2, 1); //150
		vTaskDelay(pdMS_TO_TICKS(5000));
		printf("7\n");
		dop_set(297, 2, 1); //135	
		vTaskDelay(pdMS_TO_TICKS(10000));
	    osn_set(84, 1, 0); // 0
   	 	dop_set(510, 1, 0); // 270 */
 		/*for(uint8_t i = 0; i < 12; i++) {
			ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, i, val));
			//printf("%d \\", i);
		}	
   	 	printf("0 \n");
		vTaskDelay(pdMS_TO_TICKS(3000));
   	 	for(uint8_t i = 0; i < 12; i++) {
			ESP_ERROR_CHECK(pca9685_set_pwm_value(&dev, i, s));
			//printf("%d /", i);
		}	
   	 	printf("1 \n");
		vTaskDelay(pdMS_TO_TICKS(3000));*/
		
		

    }
}
