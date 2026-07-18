#include "freertos/projdefs.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_err.h>
#include <esp_log.h>
#include <mpu6050.h>
#include <esp_timer.h>
#include <math.h>

#define ADDR 0x68
#define DT 0.001f
#define ACL_BAS 0.01f

// const float K = 0.0111111111111111;

static const char *TAG = "MPU";
static const float GRAVITY = 9.80665f;

typedef struct {
	long timer;
	uint64_t last_time;
} my_timer;

typedef struct {
	float angle_xyz[3];
	float acl_bas[3];
	float acl_max[3];
	float gyr_bas[3];
} dop_value;

dop_value dop = {0};
float post_gy = 0;

my_timer timer_grav = {
	.timer = 100000,
	.last_time = 0
};

bool begin = true;
float last_xy[2];

static float otrezok(float a, float max_a, float min_a) {
	if (a > max_a) {
		return max_a;
	}
	else if (a < min_a) {
		return min_a;
	}
	return a;
}

static void calibrate(mpu6050_dev_t dev) {
	const int kol_vo = 500;
	float acl_max[3] = {0};
	int s_max[3] = {0};
	long double acl_sred[3] = {0};
	float rot_sum[3] = {0};
	mpu6050_acceleration_t acl;
	mpu6050_rotation_t rot;
	
	for(short i = 0; i < kol_vo; i++) {		
		if(mpu6050_get_motion(&dev, &acl, &rot) == ESP_OK) {
		/*	acl_max[0] = (acl_max[0] < acl.x) ? acl.x : acl_max[0];
			acl_max[1] = (acl_max[1] < acl.y) ? acl.y : acl_max[1];
			acl_max[2] = (acl_max[2] < acl.z) ? acl.z : acl_max[2];*/
			
/*			acl_sred[0] += acl.x;
			acl_sred[1] += acl.y;
			acl_sred[2] += acl.z;*/
			
			/*rot_sum[0] = (rot_sum[0] < rot.x) ? rot.x : rot_sum[0];
			rot_sum[1] = (rot_sum[1] < rot.y) ? rot.y : rot_sum[1];*/
			rot_sum[2] = (rot_sum[2] < rot.z) ? rot.z : rot_sum[2];
			rot_sum[0] += rot.x;
			rot_sum[1] += rot.y;
			//rot_sum[2] += rot.z;
		}
		vTaskDelay(pdMS_TO_TICKS(10));	
	}
	
	for(uint8_t i = 0; i < 3; i++) {
/*		float sred = acl_sred[i] / kol_vo;
		float angle = M_PI / 2 - acos(otrezok(sred, 1, -1));*/
		dop.acl_bas[i] = acl_sred[i] / kol_vo;
		dop.acl_max[i] = acl_max[i] / s_max[i];
		dop.gyr_bas[i] = (i == 2) ? rot_sum[i] : rot_sum[i] / kol_vo;
 	}
	
	//ESP_LOGI(TAG, "Calib | X: %.4f Y: %.4f Z: %.4f", dop.acl_bas[0], dop.acl_bas[1], dop.acl_bas[2]);
}

static void set_anlge_xy(float g, float acl_angle, uint8_t index) {
	const float alpha = 0.99;
	dop.angle_xyz[index] = alpha * (dop.angle_xyz[index] + g * DT) + (1 - alpha) * acl_angle;
}

static void compl_filter_update(mpu6050_acceleration_t accel, mpu6050_rotation_t gyro) {
	float ax = accel.x - ACL_BAS; //dop.acl_bas[0];
	float ay = accel.y - ACL_BAS; //dop.acl_bas[1];
	float az = accel.z - ACL_BAS; //dop.acl_bas[2];
	
	float gx = gyro.x - dop.gyr_bas[0]; // (fabs(gyro.x) > dop.gyr_bas[0]) ? gyro.x - dop.gyr_bas[0] : 0;
	float gy = gyro.y - dop.gyr_bas[1]; //(fabs(gyro.y) > dop.gyr_bas[1]) ? gyro.y - dop.gyr_bas[1] : 0;
	float gz = (fabs(gyro.z) > dop.gyr_bas[2]) ? gyro.z - dop.gyr_bas[2] : 0;
	float g[2] = {gx, gy};
	
	float acl_anlges[2] = {M_PI / 2 - acos(otrezok(ax, 1, -1)), M_PI / 2 - acos(otrezok(ay, 1, -1))};
	 	
	float acl[2] = {accel.x, accel.y};
	for(uint8_t i = 0; i < 2; i++) {
		set_anlge_xy(g[i], acl_anlges[i], i);
/*		if(fabs(last_xy[i] - acl[i]) > 0.0046) {
			if(fabs(g[i]) > 0.2) {
				set_anlge_xy(g[i], acl_anlges[i], i);
			}
		}
		else {
			set_anlge_xy(g[i], acl_anlges[i], i);
		}
		last_xy[i] = acl[i];*/
	}
	// printf("%.1f \n", gz);
	dop.angle_xyz[2] = dop.angle_xyz[2] + gz * DT;

}

static float line_speed(mpu6050_acceleration_t accel) {
	float ax = accel.x + cos(dop.angle_xyz[0] + M_PI/2);
	//float speed = (fabs(ax) > dop.acl_max[0]) ? ax - dop.acl_bas[0] : 0; 
	float speed = (fabs(ax) > ACL_BAS) ? ax - ACL_BAS : 0;

    return speed * GRAVITY;
}

void app_main()
{
    // task
    ESP_ERROR_CHECK(i2cdev_init());
    
    mpu6050_dev_t dev = { 0 };

    ESP_ERROR_CHECK(mpu6050_init_desc(&dev, ADDR, 0, 42, 41));

    while (1)
    {
        esp_err_t res = i2c_dev_probe(&dev.i2c_dev, I2C_DEV_WRITE);
        if (res == ESP_OK)
        {
            ESP_LOGI(TAG, "Found MPU60x0 device");
            break;
        }
        ESP_LOGE(TAG, "MPU60x0 not found");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    
    mpu6050_set_full_scale_accel_range(&dev, MPU6050_ACCEL_RANGE_16);
    mpu6050_set_full_scale_gyro_range(&dev, MPU6050_GYRO_RANGE_2000);

    ESP_ERROR_CHECK(mpu6050_init(&dev));
    
    my_timer timer_print = {
		.last_time = 0,
		.timer = 1000000
	};
	my_timer timer_stop = {
		.timer = 3000000,
		.last_time = 0
	};
	bool stop = false;
	bool sbros = false;
    float speed = 0;
    
    calibrate(dev);
    mpu6050_acceleration_t accel = { 0 };
    mpu6050_rotation_t gyro = { 0 };
    for(uint8_t i = 0; i < 200; i++) {
   		compl_filter_update(accel, gyro);
		line_speed(accel);
   	}
   	speed = 0;
	begin = false;
	vTaskDelay(pdMS_TO_TICKS(3000));

    while (1)
    {
        ESP_ERROR_CHECK(mpu6050_get_motion(&dev, &accel, &gyro));
		compl_filter_update(accel, gyro);
		
		//float lineSpeed = line_speed(accel);
		speed += line_speed(accel) * DT;
        
        //speed = speed + (accel.x - dop.acl_bas[0]) * GRAVITY * DT;
        /*if (fabs(lineSpeed / GRAVITY)  < 0.005) {
			if(!stop) {
				timer_stop.last_time = esp_timer_get_time();
				stop = true;
			}
			if(!sbros) {
		        if ((esp_timer_get_time() - timer_stop.last_time > timer_stop.timer) && stop) {
					timer_stop.last_time = esp_timer_get_time();
					speed = 0;
					sbros = true;
					printf("Sbros");
				} else {
					speed *= 0.98;
				}
			}
		}
        else {
			stop = false;
			sbros = false;
        	speed += lineSpeed * DT;
        	//speed = speed + (accel.x - dop.acl_bas[0]) * GRAVITY * DT;
        }*/
        
        //compl_filter_update(&accel, &gyro);
    	//speed += line_speed(accel) * DT;

		if (esp_timer_get_time() - timer_print.last_time > timer_print.timer) {
			timer_print.last_time = esp_timer_get_time();
			
	        ESP_LOGI(TAG, "\n\n**********************************************************************");	
	        ESP_LOGI(TAG, "Speed: %.2f km/h", speed * 3.6);	
	        ESP_LOGI(TAG, "Angle - x: %.2f | y: %.2f | z: %.2f", dop.angle_xyz[0] * (180 / M_PI), dop.angle_xyz[1] * (180 / M_PI), dop.angle_xyz[2] * (180 / M_PI));	
	        ESP_LOGI(TAG, "Correct: %.4f", accel.x + cos(dop.angle_xyz[0] + M_PI/2));
			/*ESP_LOGI(TAG, "Speed: %.2f km/h | AccelX: %.4f", speed * 3.6, accel.x);
			ESP_LOGI(TAG, "ANGLE: %.2f GRAV_X: %.2f", dop.angle_xyz[0] * (180 / M_PI), cos(dop.angle_xyz[0] + M_PI/2));
	        ESP_LOGI(TAG, "Gyro:::  x=%.4f | y=%.4f | z=%.4f", gyro.x - dop.gyr_bas[0], gyro.y - dop.gyr_bas[1], gyro.z - dop.gyr_bas[2]);
            ESP_LOGI(TAG, "AngleA: %.4f", acos(otrezok(accel.x, 1, -1)));*/
			//ESP_LOGI(TAG, "BaS: %.4f | MaX: %.4f", dop.acl_bas[0], dop.acl_max[0]);
			ESP_LOGI(TAG, "Accel - x: %.4f, y: %.4f, z: %.4f", accel.x, accel.y, accel.z);
		}

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}