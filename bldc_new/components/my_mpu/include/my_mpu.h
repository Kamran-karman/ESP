#ifndef __MY_MPU_H__
#define __MY_MPU_H__

#include "xyz_type.h"
#include "mpu6050.h"

typedef struct {
	mpu6050_acceleration_t acls;
	mpu6050_rotation_t rots;
	xyz_float_t angles;
	float temp;
} my_mpu_data_t;

typedef struct {
    float filtered;
    float alpha; // Коэффициент сглаживания (от 0.0 до 1.0)
} lpf_t;

void my_mpu_init(mpu6050_dev_t *dev);

void my_mpu_update(mpu6050_dev_t *dev, my_mpu_data_t *my_mpu_data);

#endif /* __MY_MPU_H__ */
