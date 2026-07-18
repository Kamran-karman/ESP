/*
 * SPDX-FileCopyrightText: 2022-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/mcpwm_prelude.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <inttypes.h>
#include <stdio.h>
#include "pca9685.h"
#include "i2cdev.h"

#include "my_bmp.h"
#include "my_mpu.h" 
#include "mcs_comm.h"

//float height;
typedef struct{
    float P;
    float I;
    float D;
    float integral;
    float prev_error;
}pid_t;

static const char *TAG = "esc_control";

// ESC PWM parameters
#define ESC_MIN_PULSEWIDTH_US  1100  // Minimum pulse width (0% throttle)
#define ESC_MAX_PULSEWIDTH_US  2000  // Maximum pulse width (100% throttle)
#define ESC_START_PULSEWIDTH_US 1200
#define ESC_TIMEBASE_RESOLUTION_HZ 1000000 // 1MHz, 1us per tick
#define ESC_TIMEBASE_PERIOD    20000  // 20000 ticks, 20ms (50Hz)
#define ESC_STEP_DELAY_MS      15    // Delay between throttle steps
#define ESC_STEP_SIZE_US        10     // Throttle increase per step
#define TEST5_MAX_PULSE 1785

#define CONSTRAIN(val, min, max) ((val) < (min) ? (min) : ((val) > (max) ? (max) : (val)))

// GPIO pins for 6 ESCs
#define GPIO_ESC_1 39 
#define GPIO_ESC_2 40 
#define GPIO_ESC_3 36
#define GPIO_ESC_4 35 
#define GPIO_ESC_5 38 
#define GPIO_ESC_6 37

typedef struct {
    mcpwm_timer_handle_t timer;
    mcpwm_oper_handle_t operator;
    mcpwm_cmpr_handle_t comparator;
    mcpwm_gen_handle_t generator;
    int gpio;
    uint32_t current_pulse_us;
} esc_channel_t;

static mpu6050_dev_t dev;

static esc_channel_t esc_channels[6];
static int num_channels = 6;

static pid_t pid_rate_roll = {0.1f, 0.0f, 0.005f, 0, 0}; // I = 0.02 D = 0.03
static pid_t pid_rate_pitch = {0.1f, 0.0f, 0.005f, 0, 0}; // I = 0.02 D = 0.03
static pid_t pid_rate_yaw = {0.2f, 0.0f, 0.002f, 0, 0}; //I = 0.03 D 0.01
static float angle_P = 4.0f; // внешний P

static uint64_t last_control_time = 0;  

static int stop_height = 350;
static int us100_height = 0;
static int addr = 0;

static uint16_t dr_sign = 0;
static const uint16_t max_dr_sign = 10;
uint32_t arr[BUFFER_WORDS] = {0};

static bool stoop =  false;
my_mpu_data_t mpu_data = {0};
static esp_timer_handle_t periodic_timer = NULL;

int16_t pulse_widths[6] = {0};

static i2c_dev_t i2c_dev;

static void all_init(void);
static void esc_channel_init(esc_channel_t *channel, int gpio, int group_id, int timer_id);
static void esc_start(void);
void esc_control_task(void*);
void esc_test1_task(void*);
void esc_test2_task(void*);
void esc_test3_task(void*);
void esc_test4_task(void*);
void esc_test5_task(void*);
void esc_test6_task(void*);
void bmp_update_task(void*);
void mpu_update_task(void*);
void spi_task(void*);
void check_spi_task(void*);
void mcs_diag_task(void*);

static void all_init() {
	vTaskDelay(pdMS_TO_TICKS(10000));
    ESP_LOGI(TAG, "Initializing 6 ESC controllers...");

    // Initialize ESC channels
    esc_channel_init(&esc_channels[0], GPIO_ESC_1, 0, 0);
    esc_channel_init(&esc_channels[1], GPIO_ESC_2, 0, 1);
    esc_channel_init(&esc_channels[2], GPIO_ESC_3, 0, 2);
    esc_channel_init(&esc_channels[3], GPIO_ESC_4, 1, 0);
    esc_channel_init(&esc_channels[4], GPIO_ESC_5, 1, 1);
    esc_channel_init(&esc_channels[5], GPIO_ESC_6, 1, 2);

	//memset(&i2c_dev, 0, sizeof(i2c_dev_t));

//	ESP_ERROR_CHECK(i2cdev_init());
//	vTaskDelay(pdMS_TO_TICKS(100));
//	ESP_LOGI(TAG, "Initializing MPU...");
//	my_mpu_init(&dev);
//	vTaskDelay(pdMS_TO_TICKS(10));
//	ESP_LOGI(TAG, "MPU init!");
//	vTaskDelay(pdMS_TO_TICKS(1));
//	ESP_LOGI(TAG, "Initializing BMP...");
//	my_bmp_init();
//	vTaskDelay(pdMS_TO_TICKS(10));
//	ESP_LOGI(TAG, "BMP init!");
//	vTaskDelay(pdMS_TO_TICKS(1));
//	ESP_LOGI(TAG, "Initializing MCS communications...");
//	mcs_comm_init();
//	vTaskDelay(pdMS_TO_TICKS(10));
//	ESP_LOGI(TAG, "MCS communications init!");
//	vTaskDelay(pdMS_TO_TICKS(1));	
//	
//	
//	
//	ESP_ERROR_CHECK(pca9685_init_desc(&i2c_dev, PCA9685_ADDR_BASE, 0, 41, 42));
//    ESP_ERROR_CHECK(pca9685_init(&i2c_dev));
//    ESP_ERROR_CHECK(pca9685_restart(&i2c_dev));
//    
//	uint16_t freq;
//    ESP_ERROR_CHECK(pca9685_set_pwm_frequency(&i2c_dev, 50));
//    ESP_ERROR_CHECK(pca9685_get_pwm_frequency(&i2c_dev, &freq));
}

void bmp_update_task(void* arg) {
	float pressure, temperature, humidity;
	while (1) {
	    my_bmp_update(&pressure, &temperature, &humidity);
	    vTaskDelay(pdMS_TO_TICKS(50));
	}
	
    vTaskDelete(NULL);
}

void mpu_update_task(void *arg) {
	while(1) {
		vTaskDelay(pdMS_TO_TICKS(1));
		my_mpu_update(&dev, &mpu_data);
	}
}

void mpu_print_task(void*arg) {
	while(1) {
		vTaskDelay(pdMS_TO_TICKS(500));
		ESP_LOGI(TAG, "Angles: X %.2f, Y %.2f, Z %.2f", mpu_data.angles.x, mpu_data.angles.y, mpu_data.angles.z);
		//ESP_LOGI(TAG, "Height %.2f | %d", height, us100_height);
	}
}

void spi_task(void *arg) {
	spi_begin_transaction();
	vTaskDelay(pdMS_TO_TICKS(100));
	//xTaskCreate(check_spi_task, "esc_test1", 4096, NULL, 7, NULL);
	while(1) {
		spi_transaction(LOW_FLY_SIGN);
	}
	vTaskDelete(NULL);
}

void spi_process_received(uint16_t cmd_rx) {
	if (cmd_rx == LOW_FLY_SIGN) {
		addr = rx_data[1];
		us100_height = rx_data[2];
		/*for (int i = 1; i < BUFFER_WORDS; i++) {
			arr[i-1] = rx_data[i];
		}*/
	} else {
		dr_sign++;
		ESP_LOGW(TAG, "Ne tot signal: 0x%03X", cmd_rx);
		if (dr_sign > max_dr_sign) {
			stoop = true;
		}
		//vTaskDelay(pdMS_TO_TICKS(1));
	}
}

void check_spi_task(void *arg) {
	while (1) {
		vTaskDelay(pdMS_TO_TICKS(1000));
		/*for (int i = 0; i < BUFFER_WORDS; i++) {
			if (arr[i] != 0) {
				printf("\n\nVal: %" PRIu32 ", Index: %d\n\n", arr[i], i);
			}
		}*/
		printf("ADDr - 0x%03x, height - %d \n\n", addr, us100_height);
	}
}


float pid_update(pid_t *pid, float error, float dt) {
    pid->integral += error * dt;
    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error = error;
    return pid->P * error + pid->I * pid->integral + pid->D * derivative;
}

static void control_loop(xyz_float_t anglens, mpu6050_rotation_t rots,
			int16_t bas_pulse_width, int16_t pulse_widths[6]) {
	uint64_t now = esp_timer_get_time();  // время в микросекундах
    if (last_control_time == 0) {
        last_control_time = now;
        ESP_LOGW(TAG, "Very speed");
        return;
    }
    float dt = (float)(now - last_control_time) / 1000000.0f;
    last_control_time = now;
	
	// Желаемые углы (например, от пульта)
	float target_roll = 0, target_pitch = 0, target_yaw = 0;
    
    // Внешний контур (P-регулятор угла)
    float rate_set_roll = angle_P * (target_roll - anglens.x);
    float rate_set_pitch = angle_P * (target_pitch - anglens.y);
    float rate_set_yaw = angle_P * (target_yaw - anglens.z); 
    
    // Ошибки по скорости (используем гироскоп напрямую)
    float rate_error_roll = rate_set_roll - rots.x;
    float rate_error_pitch = rate_set_pitch - rots.y;
    float rate_error_yaw = rate_set_yaw - rots.z;
    
    if (us100_height > 50) {
		pid_rate_roll.I = 0.02f;
        pid_rate_pitch.I = 0.02f;
        pid_rate_yaw.I = 0.03f;
	}
    
    // Получаем управляющие сигналы для осей
    float ctrl_roll = pid_update(&pid_rate_roll, rate_error_roll, dt);
    float ctrl_pitch = pid_update(&pid_rate_pitch, rate_error_pitch, dt);
    float ctrl_yaw = pid_update(&pid_rate_yaw, rate_error_yaw, dt);
    
    if (bas_pulse_width <= ESC_MIN_PULSEWIDTH_US) {
        // ДИЗАРМ (Двигатели остановлены, ПИД-интеграторы сброшены)
        pid_rate_roll.integral = 0;
        pid_rate_pitch.integral = 0;
        pid_rate_yaw.integral = 0;
        for(int i=0; i<6; i++) pulse_widths[i] = ESC_MIN_PULSEWIDTH_US; // Глушим моторы
        
        return;
    }
    
    float mixed_pulses[6];
    
    // Задний левый (CW)
    mixed_pulses[0] = bas_pulse_width + (ctrl_pitch * 0.866f) - (ctrl_roll * 0.5f)  - ctrl_yaw;
    // Боковой левый (CCW)
    mixed_pulses[1] = bas_pulse_width + (ctrl_pitch * 0.0f)   - (ctrl_roll * 1.0f)  + ctrl_yaw;
    // Передний левый (CW)
    mixed_pulses[2] = bas_pulse_width - (ctrl_pitch * 0.866f) - (ctrl_roll * 0.5f)  - ctrl_yaw;
    // Передний правый (CCW)
    mixed_pulses[3] = bas_pulse_width - (ctrl_pitch * 0.866f) + (ctrl_roll * 0.5f)  + ctrl_yaw;
    // Боковой правый (CW)
    mixed_pulses[4] = bas_pulse_width + (ctrl_pitch * 0.0f)   + (ctrl_roll * 1.0f)  - ctrl_yaw;
    // Задний правый (CCW)
	mixed_pulses[5] = bas_pulse_width + (ctrl_pitch * 0.866f) + (ctrl_roll * 0.5f)  + ctrl_yaw;
    
    int max = TEST5_MAX_PULSE + (TEST5_MAX_PULSE - 1000) * 0.1;
    int min = TEST5_MAX_PULSE - (TEST5_MAX_PULSE - 1000) * 0.1;
    //ESP_LOGI(TAG, "MIN %d | MAX %d", min, max);
    for (uint8_t i = 0; i < 6; i++) {
		if (mixed_pulses[i] > max) {
			mixed_pulses[i] = max;
		} else if (mixed_pulses[i] < min) {
			mixed_pulses[i] = min;
		}
		pulse_widths[i] = (int16_t)mixed_pulses[i];
	}
}

static void esc_channel_init(esc_channel_t *channel, int gpio, int group_id, int timer_id)
{
    channel->gpio = gpio;
    channel->current_pulse_us = ESC_MIN_PULSEWIDTH_US;

    // Create timer
    mcpwm_timer_config_t timer_config = {
        .group_id = group_id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = ESC_TIMEBASE_RESOLUTION_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = ESC_TIMEBASE_PERIOD,
        .flags = {0}
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&timer_config, &channel->timer));

    // Create operator
    mcpwm_operator_config_t operator_config = {
        .group_id = group_id,
        .flags = {0}
    };
    ESP_ERROR_CHECK(mcpwm_new_operator(&operator_config, &channel->operator));

    // Connect timer and operator
    ESP_ERROR_CHECK(mcpwm_operator_connect_timer(channel->operator, channel->timer));

    // Create comparator
    mcpwm_comparator_config_t comparator_config = {
        .flags = {0}
    };
    ESP_ERROR_CHECK(mcpwm_new_comparator(channel->operator, &comparator_config, &channel->comparator));

    // Create generator
    mcpwm_generator_config_t generator_config = {
        .gen_gpio_num = gpio,
        .flags = {0}
    };
    ESP_ERROR_CHECK(mcpwm_new_generator(channel->operator, &generator_config, &channel->generator));

    // Set generator actions
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(
        channel->generator,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
    ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(
        channel->generator,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, channel->comparator, MCPWM_GEN_ACTION_LOW)));

    // Set initial duty cycle (0% throttle)
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(channel->comparator, 
        channel->current_pulse_us * (ESC_TIMEBASE_RESOLUTION_HZ / 1000000)));

    ESP_LOGI(TAG, "ESC channel %d initialized on GPIO %d", timer_id, gpio);
}

static void esc_set_pulse_width(esc_channel_t *channel, uint32_t pulse_width_us)
{
    if (pulse_width_us < ESC_MIN_PULSEWIDTH_US) {
        pulse_width_us = ESC_MIN_PULSEWIDTH_US;
    }
    if (pulse_width_us > ESC_MAX_PULSEWIDTH_US) {
        pulse_width_us = ESC_MAX_PULSEWIDTH_US;
    }

    channel->current_pulse_us = pulse_width_us;
    uint32_t compare_ticks = pulse_width_us * (ESC_TIMEBASE_RESOLUTION_HZ / 1000000);
    ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(channel->comparator, compare_ticks));
}

static void start_all_timers(void)
{
    for (int i = 0; i < num_channels; i++) {
        ESP_ERROR_CHECK(mcpwm_timer_enable(esc_channels[i].timer));
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(esc_channels[i].timer, MCPWM_TIMER_START_NO_STOP));
    }
}

static void stop_all_timers(void)
{
    for (int i = 0; i < num_channels; i++) {
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(esc_channels[i].timer, MCPWM_TIMER_STOP_EMPTY));
        ESP_ERROR_CHECK(mcpwm_timer_disable(esc_channels[i].timer));
    }
}

void esc_control_task(void *arg)
{
    // 1. Set all ESCs to zero throttle (1000us)
    ESP_LOGI(TAG, "Setting all ESCs to zero throttle...");
    for (int i = 0; i < num_channels; i++) {
        esc_set_pulse_width(&esc_channels[i], ESC_MIN_PULSEWIDTH_US);
    }

    // Start timers to output zero throttle signal
    start_all_timers();

    // Hold zero throttle for 2 seconds (ESC calibration)
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 2. Gradually increase throttle
    ESP_LOGI(TAG, "Starting throttle ramp...");
    uint32_t pulse_width = ESC_MIN_PULSEWIDTH_US;

    while (pulse_width <= ESC_MAX_PULSEWIDTH_US) {
        ESP_LOGI(TAG, "Throttle: %lu us", pulse_width);
        for (int i = 0; i < num_channels; i++) {
            esc_set_pulse_width(&esc_channels[i], pulse_width);
        }
        pulse_width += ESC_STEP_SIZE_US;
        vTaskDelay(pdMS_TO_TICKS(ESC_STEP_DELAY_MS));
    }

    // 3. Hold at max throttle for 3 seconds
    ESP_LOGI(TAG, "Holding at max throttle...");
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 4. Ramp down to zero throttle
    ESP_LOGI(TAG, "Ramping down to zero throttle...");
    pulse_width = ESC_MAX_PULSEWIDTH_US;
    while (pulse_width >= ESC_MIN_PULSEWIDTH_US) {
        ESP_LOGI(TAG, "Throttle: %lu us", pulse_width);
        for (int i = 0; i < num_channels; i++) {
            esc_set_pulse_width(&esc_channels[i], pulse_width);
        }
        pulse_width -= ESC_STEP_SIZE_US;
        vTaskDelay(pdMS_TO_TICKS(ESC_STEP_DELAY_MS*50));
    }

    // 5. Set to zero throttle
    ESP_LOGI(TAG, "Setting all ESCs to zero throttle...");
    for (int i = 0; i < num_channels; i++) {
        esc_set_pulse_width(&esc_channels[i], ESC_MIN_PULSEWIDTH_US);
    }
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 6. Stop all timers
    stop_all_timers();
    ESP_LOGI(TAG, "All timers stopped. Task completed.");

    vTaskDelete(NULL);
}

static void esc_start() {
	ESP_LOGI(TAG, "Start motors...");
    for (int i = 0; i < num_channels; i++) {
        esc_set_pulse_width(&esc_channels[i], ESC_MIN_PULSEWIDTH_US);
    }

    // Start timers to output zero throttle signal
    start_all_timers();
    vTaskDelay(pdMS_TO_TICKS(2000));

    // 2. Gradually increase throttle
    ESP_LOGI(TAG, "Starting throttle ramp...");
    uint32_t pulse_width = ESC_MIN_PULSEWIDTH_US;

    while (pulse_width <= ESC_START_PULSEWIDTH_US) {
        ESP_LOGI(TAG, "Throttle: %lu us", pulse_width);
        for (int i = 0; i < num_channels; i++) {
            esc_set_pulse_width(&esc_channels[i], pulse_width);
        }
        pulse_width += ESC_STEP_SIZE_US;
        vTaskDelay(pdMS_TO_TICKS(ESC_STEP_DELAY_MS));
    }

    vTaskDelay(pdMS_TO_TICKS(1000));
	for (int i = 0; i < num_channels; i++) {
        esc_set_pulse_width(&esc_channels[i], ESC_MIN_PULSEWIDTH_US);
    }
	ESP_LOGI(TAG, "All motors ready!!!");    
}

void esc_test1_task(void *arg) {
	ESP_LOGI(TAG, "Test 1 start!");
	vTaskDelay(pdMS_TO_TICKS(1000));
	int pulse_width = 1500;
	int last_pulse_width = pulse_width;
	bool vzlet = false;
	while (pulse_width <= ESC_MAX_PULSEWIDTH_US) {
        for (int i = 0; i < num_channels; i++) {
            esc_set_pulse_width(&esc_channels[i], pulse_width);
        }
        ESP_LOGI(TAG, "Pulse %d | height^ %.2f", pulse_width, height);
        if (height >= 1) {
			vzlet = true;
			last_pulse_width = pulse_width;
			ESP_LOGW(TAG, "STOOOOOP!!!");
			break;
		}
        pulse_width += ESC_STEP_SIZE_US;
        vTaskDelay(pdMS_TO_TICKS(ESC_STEP_DELAY_MS));
    }
    // 3. Hold at max throttle for 3 seconds
    

    // 4. Ramp down to zero throttle
    pulse_width -= 200;
    while (pulse_width >= ESC_MIN_PULSEWIDTH_US) {
        //ESP_LOGI(TAG, "Throttle: %lu us", pulse_width);
        for (int i = 0; i < num_channels; i++) {
            esc_set_pulse_width(&esc_channels[i], pulse_width);
        }
        pulse_width -= 10;
        vTaskDelay(pdMS_TO_TICKS(400));
    }
    
    stop_all_timers();
    if (vzlet) {
		ESP_LOGI(TAG, "Value vzlet: %d, height: %.2f", last_pulse_width, height);
		ESP_LOGI(TAG, "Test 1 complete!"); 
	} else {
		ESP_LOGW(TAG, "Test 1 ploho(");
	}

    vTaskDelete(NULL);
}

void esc_test2_task(void *arg) {
	ESP_LOGI(TAG, "Test 2 start");
	vTaskDelay(pdMS_TO_TICKS(4000));
	
	int pulse_width = 1662;
	while(pulse_width < 1670) {
		ESP_LOGI(TAG, "Value: %d", pulse_width);
		for (int i = 0; i < num_channels; i++) {
	            esc_set_pulse_width(&esc_channels[i], pulse_width);
	    }
	    vTaskDelay(pdMS_TO_TICKS(15000));
	    for (int i = 0; i < num_channels; i++) {
	            esc_set_pulse_width(&esc_channels[i], 1000);
	    }
        vTaskDelay(pdMS_TO_TICKS(7000));
	    pulse_width += 1;
	}
	
	stop_all_timers();
	ESP_LOGI(TAG, "Test complete");
	vTaskDelete(NULL);
}

void esc_test3_task(void *arg) {
	ESP_LOGI(TAG, "Test 3 start");
	vTaskDelay(pdMS_TO_TICKS(4000));
	for (int i = 0; i < num_channels; i++) {
		ESP_LOGI(TAG, "Pin # %d | luch %d", esc_channels[i].gpio, i + 1);
        esc_set_pulse_width(&esc_channels[i], 1400);
        vTaskDelay(pdMS_TO_TICKS(5000));
        ESP_ERROR_CHECK(mcpwm_timer_start_stop(esc_channels[i].timer, MCPWM_TIMER_STOP_EMPTY));
        ESP_ERROR_CHECK(mcpwm_timer_disable(esc_channels[i].timer));
    }
    ESP_LOGI(TAG, "Test complete");
	vTaskDelete(NULL);
}

void esc_test4_task(void *arg) {
	ESP_LOGI(TAG, "Test 4 start");
	vTaskDelay(pdMS_TO_TICKS(2000));
	int pulse_widht = (int)(intptr_t)arg; 
	ESP_LOGI(TAG, "Pulse widht %d", pulse_widht);
	for (int i = 0; i < num_channels; i++) {
        esc_set_pulse_width(&esc_channels[i], pulse_widht);
    }
    vTaskDelay(pdMS_TO_TICKS(30000));
    stop_all_timers();
    ESP_LOGI(TAG, "Test complete");
	vTaskDelete(NULL);
}

void dop_tsak(void *arg) {
	int *pulse_widht = (int*)arg;
	int step_height = 0.1 * stop_height;
	
	// Задача работает, пока не взведен флаг аварии И пульс в пределах нормы
	while(!stoop && (*pulse_widht) <= TEST5_MAX_PULSE) {
		vTaskDelay(pdMS_TO_TICKS(2000));
		if (stoop) break; // Проверка после выхода из задержки
		
		if (us100_height >= step_height) {
			step_height += 0.1 * stop_height;
		} else {
			(*pulse_widht) += 2;
		}
	}
	
	ESP_LOGI(TAG, "Task 'dop' safely exiting...");
	vTaskDelete(NULL); // Безопасное самоудаление
}

void pinching_task(void *arg) {
	int *pulse_widht = (int*)arg;
	(*pulse_widht) -= 30;
	while((*pulse_widht) >= 1650) {
		vTaskDelay(pdMS_TO_TICKS(100));
		(*pulse_widht)--;
	}
	vTaskSuspend(NULL);
}

void test5_print_task(void *arg) {
	int *pulse_widht = (int*)arg;
	while(!stoop) {
		vTaskDelay(pdMS_TO_TICKS(500));
		if (stoop) break; // Не пишем в логи, если пошел процесс остановки
		
		ESP_LOGI(TAG, "Cur height: %d (addr: 0x%03X), Cur pule: %d", us100_height, addr, *pulse_widht);
		for (int i = 0; i < num_channels; i++) {
        	ESP_LOGI(TAG, "Pulse %d = %d", i, pulse_widths[i]);
    	}
	}
	
	ESP_LOGI(TAG, "Task 'print' safely exiting...");
	vTaskDelete(NULL); // Безопасное самоудаление
}
static void pid_timer_callback(void *arg) {
    TaskHandle_t task_handle = (TaskHandle_t)arg;
    xTaskNotifyGive(task_handle); // Будим таску регулирования
}

void esc_test5_task(void *arg) {
	ESP_LOGI(TAG, "Test 5 start");
	vTaskDelay(pdMS_TO_TICKS(2000));
	uint64_t last_time = esp_timer_get_time();
	int pulse_widht = (TEST5_MAX_PULSE - 1000) * 0.93 + 1000;
	//uint16_t pulse_widths[6] = {0};

	
	stoop = false; // Сбрасываем флаг перед стартом подзадач

	// Нам больше не нужно сохранять хендлы dop и print, так как они удаляются сами
	xTaskCreate(dop_tsak, "dop", 2048 , (void*)&pulse_widht, 9, NULL);
	xTaskCreate(test5_print_task, "test5_print", 4096, (void*)&pulse_widht, 5, NULL);
	
	while (esp_timer_get_time() - last_time <= 120  * 1000 * 1000) {
		//ESP_LOGI(TAG, "Cur height: %d (addr: 0x%03X), Cur pule: %d", us100_height, addr, pulse_widht);
		if ((us100_height >= stop_height || pulse_widht > TEST5_MAX_PULSE) && !stoop) {
			stoop = true;
			ESP_LOGW(TAG, "STOOOOOOP!!!!");
			ESP_LOGW(TAG, "H: %d | Ang: x = %.2f, y = %.2f, z = %.2f, Pulse: %d", us100_height, mpu_data.angles.x, mpu_data.angles.y, mpu_data.angles.z, pulse_widht);
			break;
			//xTaskCreate(pinching_task, "pinching", 1024 , (void*)&pulse_widht, 9, &pinching);
		} 
		if (pulse_widht < 1650) {
			stoop = true;
			break;
		}
		my_mpu_update(&dev, &mpu_data);
		control_loop(mpu_data.angles, mpu_data.rots, pulse_widht, pulse_widths);
		for (int i = 0; i < num_channels; i++) {
        	esc_set_pulse_width(&esc_channels[i], pulse_widths[i]);
        	//int a = 0;
    	}
		//vTaskDelay(pdMS_TO_TICKS(2));
		ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
	}
	
	for (int i = 0; i < num_channels; i++) {
		esc_set_pulse_width(&esc_channels[i], ESC_MIN_PULSEWIDTH_US);
	}
	stop_all_timers();
	if (stoop) {
		ESP_LOGI(TAG, "Test complete GOOD!");
    	//vTaskDelete(pinching);
	} else {
		ESP_LOGE(TAG, "Test complete BAD!");
	}
	
	vTaskDelete(NULL);
}

void esc_test6_task(void *arg) {
	ESP_LOGI(TAG, "Test 6 start");
	vTaskDelay(pdMS_TO_TICKS(2000));
	
	for (int i = 0; i < num_channels; i++) {
    	esc_set_pulse_width(&esc_channels[i], 1400);
    	//int a = 0;
	}
	vTaskDelay(pdMS_TO_TICKS(30000));
	ESP_LOGI(TAG, "Height %.2f", us100_height);
	stop_all_timers();
	ESP_LOGI(TAG, "Test complete!");
	vTaskDelete(NULL);
}

void app_main(void)
{
	all_init();
	
	TaskHandle_t test5 = NULL;
	int max = TEST5_MAX_PULSE + (TEST5_MAX_PULSE - 1000) * 0.1;
    int min = TEST5_MAX_PULSE - (TEST5_MAX_PULSE - 1000) * 0.1;
    ESP_LOGW(TAG, "\nMIN %d | MAX %d\n", min, max);
	
	
	esc_start(); 
//	vTaskDelay(pdMS_TO_TICKS(200));
//	xTaskCreate(spi_task, "spi", 4096, NULL, 10, NULL);
//	xTaskCreate(bmp_update_task, "bmp_update", 4096, NULL, 4, NULL);
//	vTaskDelay(pdMS_TO_TICKS(200));
//	xTaskCreate(mpu_update_task, "mpu_update", 4096, NULL, 1, NULL);
//	vTaskDelay(pdMS_TO_TICKS(200));
//	xTaskCreate(mpu_print_task, "mpu_print", 4096, NULL, 1, NULL);
//	for(uint8_t i = 0; i < 12; i++) {
//		ESP_ERROR_CHECK(pca9685_set_pwm_value(&i2c_dev, i, 510));
//	}

	ESP_LOGI(TAG, "Height %.2f", height);
	//stop_all_timers();
	    
	xTaskCreate(esc_test3_task, "esc_test5", 4096, NULL, 10, &test5);    
	//xTaskCreate(esc_test4_task, "esc_test", 4096, (void*)1600, 10, NULL); 
	vTaskDelay(pdMS_TO_TICKS(200));
	//xTaskCreate(esc_control_task, "esc_control", 4096, NULL, 5, NULL);
	
	const esp_timer_create_args_t timer_args = {
        .callback = &pid_timer_callback,
        .name = "pid_timer",
        .arg = (void*)test5,
    };
    ESP_ERROR_CHECK(esp_timer_create(&timer_args, &periodic_timer));
    //ESP_ERROR_CHECK(esp_timer_start_periodic(periodic_timer, 2000)); 
}