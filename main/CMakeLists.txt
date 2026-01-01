idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES as5600 foc bldc_motor driver esp_timer nvs_flash)
