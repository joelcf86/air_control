idf_component_register(SRCS "main.c" "fa_solid.c" "snow.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_lcd esp_driver_spi esp_driver_ledc esp_timer esp_driver_i2c)
