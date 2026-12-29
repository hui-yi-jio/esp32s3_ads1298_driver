#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

void bmi270_init(void);
void bmi270_read(float *data);
void bmi270_read_temperature(float *temp_c);
void bmi270_read_chip_id(uint8_t *chip_id);
