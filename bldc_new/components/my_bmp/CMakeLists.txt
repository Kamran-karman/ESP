idf_component_register(SRCS "my_bmp.c"
                    INCLUDE_DIRS "include"
                    PRIV_REQUIRES bmp280 esp_system esp_timer freertos)
