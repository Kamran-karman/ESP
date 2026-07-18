
#ifndef __MY_BMP_H__
#define __MY_BMP_H__

extern float height;

float my_bmp_get_height(float pressure, float t);

void my_bmp_init(void);

void my_bmp_update(float *pressure, float *temperature, float *humidity);

#endif /* __MY_BMP_H__ */
