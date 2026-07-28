idf_component_register(SRCS "bno055_collision.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_driver_gpio esp_driver_i2c)
