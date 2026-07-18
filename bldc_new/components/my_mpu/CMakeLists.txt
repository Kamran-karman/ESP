idf_component_register(SRCS "my_mpu.c"
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES mpu6050 xyz_type esp_system esp_timer freertos)

