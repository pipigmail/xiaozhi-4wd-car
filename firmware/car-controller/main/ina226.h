#ifndef INA226_H
#define INA226_H

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"

bool ina226_init(i2c_master_bus_handle_t bus, uint8_t addr);
float ina226_voltage_v(void);
float ina226_current_a(void);
int   ina226_battery_pct(void);
void  ina226_debug(char *buf, size_t len);

#endif
