#include "ina226.h"
#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG_INA "INA226"
#define INA226_ADDR        0x40
#define INA226_REG_CONFIG  0x00
#define INA226_REG_SHUNT   0x01
#define INA226_REG_BUS     0x02
#define INA226_REG_CALIB   0x05

#define SHUNT_OHM          0.1f
#define INA226_BUS_LSB     0.001189f

static i2c_master_dev_handle_t s_ina = NULL;

static esp_err_t read_reg(uint8_t reg, int16_t *out)
{
    if (!s_ina) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = {0};
    esp_err_t err = i2c_master_transmit_receive(s_ina, &reg, 1, buf, 2, pdMS_TO_TICKS(200));
    if (err != ESP_OK) return err;
    *out = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    return ESP_OK;
}

static esp_err_t write_reg(uint8_t reg, uint16_t val)
{
    if (!s_ina) return ESP_ERR_INVALID_STATE;
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_master_transmit(s_ina, buf, sizeof(buf), pdMS_TO_TICKS(50));
}

bool ina226_init(i2c_master_bus_handle_t bus, uint8_t addr)
{
    if (addr >= 0x40 && addr <= 0x4F) {
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addr,
            .scl_speed_hz = 100000,
        };
        if (i2c_master_bus_add_device(bus, &cfg, &s_ina) == ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
            write_reg(INA226_REG_CONFIG, 0x4127);
            write_reg(INA226_REG_CALIB, 0x0800);
            int16_t bus_raw = 0;
            esp_err_t e = read_reg(INA226_REG_BUS, &bus_raw);
            float v = (float)bus_raw * INA226_BUS_LSB;
            ESP_LOGI(TAG_INA, "init @0x%02X read=0x%x bus=%.2fV", addr, e, v);
            return (e == ESP_OK && v > 0.5f);
        }
        return false;
    }

    for (uint8_t a = 0x40; a <= 0x4F; a++) {
        if (i2c_master_probe(bus, a, pdMS_TO_TICKS(40)) != ESP_OK) {
            continue;
        }
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = a,
            .scl_speed_hz = 100000,
        };
        if (i2c_master_bus_add_device(bus, &cfg, &s_ina) != ESP_OK) {
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        write_reg(INA226_REG_CONFIG, 0x4127);
        write_reg(INA226_REG_CALIB, 0x0800);
        ESP_LOGI(TAG_INA, "found @0x%02X via probe", a);
        return true;
    }
    ESP_LOGE(TAG_INA, "no INA226 addr responded");
    return false;
}

float ina226_voltage_v(void)
{
    int16_t raw = 0;
    if (read_reg(INA226_REG_BUS, &raw) != ESP_OK) return -1.0f;
    return (float)raw * INA226_BUS_LSB;
}
float ina226_current_a(void)
{
    int16_t raw = 0;
    if (read_reg(INA226_REG_SHUNT, &raw) != ESP_OK) return 0.0f;
    float shunt_v = (float)raw * 0.0000025f;
    return shunt_v / SHUNT_OHM;
}

int ina226_battery_pct(void)
{
    float v = ina226_voltage_v();
    if (v < 0) return -1;
    if (v >= 8.40f) return 100;
    if (v >= 8.20f) return 95;
    if (v >= 8.00f) return 85;
    if (v >= 7.80f) return 70;
    if (v >= 7.60f) return 55;
    if (v >= 7.40f) return 40;
    if (v >= 7.20f) return 25;
    if (v >= 7.00f) return 12;
    if (v >= 6.80f) return 5;
    return 0;
}

void ina226_debug(char *buf, size_t len)
{
    if (!s_ina) {
        snprintf(buf, len, "INA226 not init");
        return;
    }
    int16_t cfg = 0, shunt = 0, bus = 0;
    uint8_t reg_fe = 0xFE, m[2] = {0};
    uint8_t reg_ff = 0xFF, d[2] = {0};
    i2c_master_transmit_receive(s_ina, &reg_fe, 1, m, 2, pdMS_TO_TICKS(50));
    i2c_master_transmit_receive(s_ina, &reg_ff, 1, d, 2, pdMS_TO_TICKS(50));
    read_reg(INA226_REG_CONFIG, &cfg);
    read_reg(INA226_REG_SHUNT, &shunt);
    read_reg(INA226_REG_BUS, &bus);
    uint16_t mfr = ((uint16_t)m[0] << 8) | m[1];
    uint16_t die = ((uint16_t)d[0] << 8) | d[1];
    snprintf(buf, len,
             "INA dbg: mfr=0x%04X die=0x%04X cfg=0x%04X bus_raw=0x%04X(%d,=%.2fV) shunt_raw=0x%04X(%d)",
             mfr, die, (uint16_t)cfg, (uint16_t)bus, bus, (float)bus * INA226_BUS_LSB,
             (uint16_t)shunt, shunt);
}
