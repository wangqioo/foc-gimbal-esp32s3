idf_component_register(SRCS "bldc_motor.c"
                    INCLUDE_DIRS "include"
                    REQUIRES driver foc as5600 esp_timer)
