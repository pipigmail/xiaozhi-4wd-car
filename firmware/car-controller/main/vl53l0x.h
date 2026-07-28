#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

typedef struct {
    i2c_master_dev_handle_t dev;
    uint8_t stop_variable;
} vl53l0x_t;

bool vl53l0x_init(vl53l0x_t *s);
uint16_t vl53l0x_read_range_single_mm(vl53l0x_t *s);
esp_err_t vl53l0x_set_address(vl53l0x_t *s, uint8_t new_addr);
