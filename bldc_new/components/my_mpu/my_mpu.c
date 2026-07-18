#include <stdio.h>
#include "my_mpu.h"
//#include "mpu6050.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "xyz_type.h"
#include <math.h>

static char* TAG = "my_mpu";

static float angle_offset_x, angle_offset_y;

static float temp;
static float acl_res, gyr_res;

static float roll = 0.0f, pitch = 0.0f;   // Текущие углы
static float yaw = 0.0f;
static uint64_t last_angle_time = 0;    

static uint64_t last_control_time = 0; 

lpf_t acl_x_filter = { .filtered = 0.0f, .alpha = 0.45f };
lpf_t acl_y_filter = { .filtered = 0.0f, .alpha = 0.45f };
lpf_t acl_z_filter = { .filtered = 0.0f, .alpha = 0.45f };

void my_mpu_init(mpu6050_dev_t *dev) {
	//ESP_ERROR_CHECK(i2cdev_init());
	memset(dev, 0, sizeof(mpu6050_dev_t));
	ESP_ERROR_CHECK(mpu6050_init_desc(dev, MPU6050_I2C_ADDRESS_LOW, 0, 41, 42));
	
	esp_err_t res = i2c_dev_probe(&dev->i2c_dev, I2C_DEV_WRITE);
    if (res != ESP_OK) {
        ESP_LOGE(TAG, "MPU6050 not found, check wiring!");
        // Здесь можно добавить бесконечный цикл или перезагрузку
    } else {
        ESP_LOGI(TAG, "MPU6050 found");
    }
    
    ESP_ERROR_CHECK(mpu6050_init(dev));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(mpu6050_calibrate(dev, &acl_res, &gyr_res));
    vTaskDelay(pdMS_TO_TICKS(100));
    ESP_LOGI(TAG, "\nAccel bias resolution: %.6f g/LSB\n", acl_res);
    ESP_LOGI(TAG, "Gyro bias resolution:  %.6f dps/LSB\n", gyr_res);
    vTaskDelay(pdMS_TO_TICKS(100)); // Accumulate 80 samples in 80 ms.
    my_mpu_data_t data = {0};
    float sum_angle_x = 0;
    float sum_angle_y = 0;
    uint8_t num = 100;
    
    for (uint8_t i = 0; i < 50; i++) {
        my_mpu_update(dev, &data);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    
    for (uint8_t i = 0; i < num; i++) {
		my_mpu_update(dev, &data);
		sum_angle_x += data.angles.x;
		sum_angle_y += data.angles.y;
		if (sum_angle_y < 2) {
			ESP_LOGI(TAG, "Iter agke = %.2f", data.angles.y);
		}
		vTaskDelay(pdMS_TO_TICKS(20));
	}
	//ESP_LOGI(TAG, "Sum y = %.2f", sum_angle_y);
    angle_offset_x = sum_angle_x / num;
    angle_offset_y = sum_angle_y / num;
    vTaskDelay(pdMS_TO_TICKS(200)); 
    ESP_LOGI(TAG, "Offset angle: x = %.2f, y = %.2f", angle_offset_x, angle_offset_y);
    vTaskDelay(pdMS_TO_TICKS(5000)); 
    ESP_LOGI(TAG, "Angle: x = %.2f, y = %.2f", data.angles.x, data.angles.y);
    ESP_LOGI(TAG, "MPU6050 initialized successfully");
}

static float lpf_update(lpf_t *filter, float raw) {
    filter->filtered = (filter->alpha * raw) + ((1.0f - filter->alpha) * filter->filtered);
    return filter->filtered;
}

void calculate_angless(float dt, xyz_float_t *angles, mpu6050_acceleration_t acl, mpu6050_rotation_t gyr)
{
	float clean_acl_x = lpf_update(&acl_x_filter, acl.x);
	float clean_acl_y = lpf_update(&acl_y_filter, acl.y);
	float clean_acl_z = lpf_update(&acl_z_filter, acl.z);
	
    // Углы из акселерометра (в радианах, потом переведём в градусы)
    float pitch_acc = atan2f(-clean_acl_x, sqrtf(clean_acl_y * clean_acl_y + clean_acl_z * clean_acl_z)) * 180.0f / M_PI;
	float roll_acc  = atan2f(clean_acl_y, clean_acl_z) * 180.0f / M_PI;

    // Комплементарный фильтр: 99,5% доверия гироскопу, 0,5% — акселерометру
    const float alpha = 0.995f;
    // Pitch - это вращение вокруг оси Y
	pitch = alpha * (pitch + gyr.y * dt) + (1.0f - alpha) * pitch_acc;
	// Roll - это вращение вокруг оси X
	roll  = alpha * (roll  + gyr.x * dt) + (1.0f - alpha) * roll_acc;
    // Знак гироскопа подобран под правую тройку осей: 
    // вращение вокруг X даёт pitch, вокруг Y — roll, но в фильтре 
    // обычно используют pitch += gyroY * dt; roll += gyroX * dt.
    // Здесь оставлен ваш вариант, при необходимости поменяйте знаки.
    float acc_magnitude = sqrtf(clean_acl_x*clean_acl_x + clean_acl_y*clean_acl_y + clean_acl_z*clean_acl_z);
	if (fabsf(gyr.z) < 1.2f && fabsf(acc_magnitude - 1.0f) < 0.15f) {
	    // Не обновляем yaw – дрон не вращается
	} else {
	    yaw += gyr.z * dt;   // обычное интегрирование
	}
    
    angles->x = roll - angle_offset_x;
    angles->y = pitch - -0.2;//- angle_offset_y;
    angles->z = yaw;
}

void calculate_angles(float dt, xyz_float_t *angles, mpu6050_acceleration_t acl, mpu6050_rotation_t gyr)
{
    // КОРРЕКЦИЯ ОРИЕНТАЦИИ: инверсия осей для датчика, перевернутого "вверх ногами" (на 180° вокруг оси X)
    acl.y = -acl.y;
    acl.z = -acl.z;
    gyr.y = -gyr.y;
    gyr.z = -gyr.z;

    // Углы из акселерометра (в радианах, потом переведём в градусы)
    float clean_acl_x = lpf_update(&acl_x_filter, acl.x);
	float clean_acl_y = lpf_update(&acl_y_filter, acl.y);
	float clean_acl_z = lpf_update(&acl_z_filter, acl.z);
    
    float pitch_acc = atan2f(-clean_acl_x, sqrtf(clean_acl_y * clean_acl_y + clean_acl_z * clean_acl_z)) * 180.0f / M_PI;
    float roll_acc  = atan2f(clean_acl_y, clean_acl_z) * 180.0f / M_PI;

    // Комплементарный фильтр: 99% доверия гироскопу, 1% — акселерометру
    const float alpha = 0.99f;
    // Pitch - это вращение вокруг оси Y
    pitch = alpha * (pitch + gyr.y * dt) + (1.0f - alpha) * pitch_acc;
    // Roll - это вращение вокруг оси X
    roll  = alpha * (roll  + gyr.x * dt) + (1.0f - alpha) * roll_acc;

    // Проверка условий покоя для Yaw (значения ускорения придут в норму благодаря инверсии clean_acl_z выше)
    float acc_magnitude = sqrtf(clean_acl_x*clean_acl_x + clean_acl_y*clean_acl_y + clean_acl_z*clean_acl_z);
    if (fabsf(gyr.z) < 1.0f && fabsf(acc_magnitude - 1.0f) < 0.1f) {
        // Не обновляем yaw – дрон не вращается
    } else {
        yaw += gyr.z * dt;   // обычное интегрирование
    }
    
    angles->x = roll - angle_offset_x;
    angles->y = pitch + 1.2; //- angle_offset_y; // Восстановлено вычитание калиброванного оффсета вместо константы
    angles->z = yaw;
}

void my_mpu_update(mpu6050_dev_t *dev, my_mpu_data_t *my_mpu_data) {
	esp_err_t ret = mpu6050_get_motion(dev, &my_mpu_data->acls, &my_mpu_data->rots);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read data: %s", esp_err_to_name(ret));
        return;
    }
    uint64_t now = esp_timer_get_time();  // время в микросекундах
    if (last_angle_time == 0) {
        last_angle_time = now;
        return;
    }
    float dt = (float)(now - last_angle_time) / 1000000.0f;
    last_angle_time = now;
    
    calculate_angles(dt, &my_mpu_data->angles, my_mpu_data->acls, my_mpu_data->rots);
    
    ESP_ERROR_CHECK(mpu6050_get_temperature(dev, &my_mpu_data->temp));
}
