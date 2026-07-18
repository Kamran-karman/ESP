#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>
#include <unistd.h>
#include "driver/mcpwm_cmpr.h"
#include "driver/mcpwm_gen.h"
#include "driver/mcpwm_oper.h"
#include "driver/mcpwm_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/mcpwm_prelude.h"
#include "hal/mcpwm_types.h"
#include "soc/clk_tree_defs.h"
#include <esp_timer.h>
#include "my_bmp.h"

#define BLDC_RESOL_HZ 1000000
#define BLDC_PERIOD 20000

#define MOTOR_PIN_LF 18
#define MOTOR_PIN_LM 17
#define MOTOR_PIN_LB 16
#define MOTOR_PIN_RF 39
#define MOTOR_PIN_RM 38
#define MOTOR_PIN_RB 37

#define MOTOR_MIN_CMPR_VAL 10
#define MOTOR_VIS_CMPR_VAL 666
#define MOTOR_MAX_CMPR_VAL 1000
#define MOTOR_CMPR_STEP 100

#define MOTOR_MIN_CMPR_CHECK(a, b) MOTOR_MIN_CMPR_VAL > a - b ? a : a - b
#define MOTOR_MAX_CMPR_CHECK(a, b) MOTOR_MAX_CMPR_VAL < a + b ? a : a + b

static const char *TAG = "MOTOR";

//float height = 0;

static mcpwm_cmpr_handle_t cmprs[2][3] = {
	{NULL}, {NULL},
};

struct motors_t {
	bool x_update;
	bool y_update;
	bool z_update;
	int x_val[2];
	int y_val[2];
	int z_val;
};

static struct motors_t motors_xyz = {0};

struct test_t{
	int cmpr_val[2][3];
	mcpwm_cmpr_handle_t cmprs[2][3];
};

static struct test_t motors = {{{0}, {0}}, {{NULL}, {NULL}}};

static int cmpr_val_check(int, int, int8_t);

static void mcpwm_timer_init(uint8_t group_id, mcpwm_timer_handle_t *timer) {
	mcpwm_timer_config_t timer_cfg = {
		.group_id = group_id,
		.clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
		.resolution_hz = BLDC_RESOL_HZ,
		.period_ticks = BLDC_PERIOD,
		.count_mode = MCPWM_TIMER_COUNT_MODE_UP,
	};
	ESP_ERROR_CHECK(mcpwm_new_timer(&timer_cfg, timer));
}

static void mcpwm_cmpr_init(mcpwm_oper_handle_t oper, mcpwm_cmpr_handle_t *cmpr) {
	mcpwm_comparator_config_t cmpr_cfg = {
		.flags.update_cmp_on_tez = true,
	};
	ESP_ERROR_CHECK(mcpwm_new_comparator(oper, &cmpr_cfg, cmpr));
}

static void mcpwm_init(uint8_t group_id, uint8_t pins[]) {
	for (uint8_t i = 0; i < 3; i++) {
		// Инициализация таймера
		mcpwm_timer_handle_t timer = NULL;
		mcpwm_timer_init(group_id, &timer);
		
		// Инициализация оператора
		mcpwm_oper_handle_t oper = NULL;
		mcpwm_operator_config_t oper_cfg = {
			.group_id = group_id,
		};
		ESP_ERROR_CHECK(mcpwm_new_operator(&oper_cfg, &oper));
		ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper, timer));
		
		// Инициализация компаратора
		mcpwm_cmpr_init(oper, &cmprs[group_id][i]);
		
		// Инициализация генератора
		mcpwm_gen_handle_t gen = NULL;
		mcpwm_generator_config_t gen_cfg = {
			.gen_gpio_num = pins[i],
		};
		ESP_ERROR_CHECK(mcpwm_new_generator(oper, &gen_cfg, &gen));
		
		// Финальная настройка ШИМ
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[group_id][i], 0));
		ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen, 
		MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)));
		
		ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen, 
		MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, cmprs[group_id][i], MCPWM_GEN_ACTION_LOW)));
		ESP_ERROR_CHECK(mcpwm_timer_enable(timer));
		ESP_ERROR_CHECK(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP));
	}	
}

void mcpwm_set_x_val(int x, int8_t dir) {
	int cmp_ticks;
	if (x != 0) {
		cmp_ticks = cmpr_val_check(motors_xyz.x_val[0], x, dir);
		//cmp_ticks = motors_xyz.x_val[0] + x * dir;
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[0][0], cmp_ticks));
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[1][0], cmp_ticks));
		//cmp_ticks = motors_xyz.x_val[0] - x * dir;
		cmp_ticks = cmpr_val_check(motors_xyz.x_val[0], x, -dir);
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[0][2], cmp_ticks));
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[1][2], cmp_ticks));
		motors_xyz.x_val[0] = cmp_ticks;
		motors_xyz.x_val[1] = cmp_ticks;
	} else {
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[0][0], MOTOR_MIN_CMPR_VAL));
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[1][0], MOTOR_MIN_CMPR_VAL));
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[0][2], MOTOR_MIN_CMPR_VAL));
		ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[1][2], MOTOR_MIN_CMPR_VAL));
	}
}

void mcpwm_set_y_val(int y, int8_t dir) {
	int cmp_ticks;
	if (y != 0) {
		int8_t storon = 1;
		for (uint8_t i = 0; i < 2; i++) {
			//cmp_ticks = motors_xyz.y_val[i] + y * storon * dir;
			cmp_ticks = cmpr_val_check(motors_xyz.y_val[0], y, dir * storon);
			for (uint8_t j = 0; j < 3; j++) {
				ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[i][j], cmp_ticks));
			}
			motors_xyz.y_val[i] = cmp_ticks;
			storon = -1;
		}
	} else {
		for (uint8_t i = 0; i < 2; i++) {
			cmp_ticks = motors_xyz.y_val[i];
			for (uint8_t j = 0; j < 3; j++) {
				ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[i][j], cmp_ticks));
			}
		}
	}
}

void mcpwm_set_z_val(int z) {
	if (z != -1) {
		for (uint8_t i = 0; i < 2; i++) {
			for (uint8_t j = 0; j < 3; j++) {
				int cmp_ticks = (z <= MOTOR_MAX_CMPR_VAL && z >= MOTOR_MIN_CMPR_VAL) ? z : motors_xyz.z_val;
				ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[i][j], cmp_ticks));
				motors_xyz.z_val = cmp_ticks;
			}
		}
	} else {
		for (uint8_t i = 0; i < 2; i++) {
			for (uint8_t j = 0; j < 3; j++) {
				ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(cmprs[i][j], MOTOR_VIS_CMPR_VAL));
			}
		}
	}
}


void motors_init() {
	uint8_t pins[2][3] = {
		{MOTOR_PIN_LF, MOTOR_PIN_LM, MOTOR_PIN_LB},
		{MOTOR_PIN_RF, MOTOR_PIN_RM, MOTOR_PIN_RB}
	};
	mcpwm_init(0, pins[0]);
	mcpwm_init(1, pins[1]);
}

void motors_vertik_move(int z) {
	if (z != motors_xyz.z_val) {
		if (z >= MOTOR_MIN_CMPR_VAL) {
			if (abs(z - motors_xyz.z_val) > MOTOR_CMPR_STEP) {
				mcpwm_set_z_val(motors_xyz.z_val + 100);
				motors_xyz.z_update = true;
			} else {
				mcpwm_set_z_val(z);
			}
		} else {
			ESP_LOGW(TAG, "Value %d < min value (%d)", z, MOTOR_MIN_CMPR_VAL);
		}
	}
}

void test_one() {
	printf("UP\n");
        mcpwm_set_z_val(1200);
        sleep(2);
        
        printf("STOP\n");
        mcpwm_set_z_val(0);
        sleep(2);
        
        printf("DOWN\n");
        mcpwm_set_z_val(800);
        sleep(2);
        
        printf("LEFT\n");
        mcpwm_set_y_val(1200, 1);
        sleep(2);
        
        printf("STOP\n");
        mcpwm_set_y_val(0, 1);
        sleep(2);
        
        printf("RIGHT\n");
        mcpwm_set_y_val(1200, -1);
        sleep(2);
        
        printf("STOP\n");
        mcpwm_set_y_val(0, -1);
        sleep(2);
        
        printf("FRONT\n");
        mcpwm_set_x_val(1200, 1);
        sleep(2);
        
        printf("STOP\n");
        mcpwm_set_x_val(0, 1);
        sleep(2);
        
        printf("BACK\n");
        mcpwm_set_x_val(1200, -1);
        sleep(2);
        
        printf("STOP\n");
        mcpwm_set_x_val(0, -1);
        sleep(2);
}


void app_main(void)
{
	motors_init();
	bmp_init();
	
	float temp, pres, hum;
	
	int cmpr_val = 0;
	int step = 100;
	bool stop = false;
	
	uint64_t last_time = esp_timer_get_time();
	
    while (true) {
        //test_one();
        bmp_update(&pres, &temp, &hum);
        if (height > 1) {
			stop = true;
		} //else {
			//printf("Height: %.2f \n", height);
		//}
        
        if (cmpr_val < 0) {
			break;
		}
        if (!stop) {
	        if (esp_timer_get_time() - last_time > 3000000) {    
				ESP_LOGI(TAG, "Cur val: %d, H: %.2f", cmpr_val, height);    
				last_time = esp_timer_get_time();
				mcpwm_set_z_val(cmpr_val);
				cmpr_val += step;
			}
        } else {
			if (esp_timer_get_time() - last_time > 250000) {        
				last_time = esp_timer_get_time();
				mcpwm_set_z_val(cmpr_val);
				cmpr_val -= 20;
			}
		}
        
    }
    ESP_LOGI(TAG, "End test");
}

static int cmpr_val_check(int cur, int corr, int8_t dir) {
	if (dir == 1) {
		return MOTOR_MAX_CMPR_CHECK(cur, corr);
	} 
	return MOTOR_MIN_CMPR_CHECK(cur, corr);
}
