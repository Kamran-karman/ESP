extern float height;

float get_height(float pressure, float t);

void bmp_init(void);

void bmp_update(float *pressure, float *temperature, float *humidity);
