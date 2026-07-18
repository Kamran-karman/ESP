#ifndef __MY_PCA_H__
#define __MY_PCA_H__

#include <stdint.h>
#include "i2cdev.h"

#define PCA_CLK 25000000
#define SERVOS_FREQ 50

void my_pca_init(i2c_dev_t *dev);

void my_pca_set_zero_angle(i2c_dev_t *dev);

void my_pca_set_angle_now(i2c_dev_t *dev, float angle, uint8_t n, uint8_t a, uint8_t group_id);

void my_pca_set_angle_slow(i2c_dev_t *dev, float end_angle, uint8_t speed, uint8_t n, uint8_t a, uint8_t group_id);

float my_pca_get_cur_angle();

#endif /* __MY_PCA_H__ */
