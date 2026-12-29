idf_component_register(
    SRCS "bmi270.c" "bmi270_config_file.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_i2c
)
