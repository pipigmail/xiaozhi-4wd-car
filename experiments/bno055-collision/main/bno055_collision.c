#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "bno055_collision";

#define I2C_MASTER_PORT I2C_NUM_0
#define I2C_MASTER_SDA_IO GPIO_NUM_8
#define I2C_MASTER_SCL_IO GPIO_NUM_9
#define I2C_MASTER_FREQ_HZ 400000
#define I2C_MASTER_TIMEOUT_MS 1000

#define BNO055_ADDR_PRIMARY 0x28
#define BNO055_ADDR_SECONDARY 0x29

#define BNO055_REG_CHIP_ID 0x00
#define BNO055_REG_PAGE_ID 0x07
#define BNO055_REG_ACC_DATA_X_LSB 0x08
#define BNO055_REG_MAG_DATA_X_LSB 0x0E
#define BNO055_REG_GYR_DATA_X_LSB 0x14
#define BNO055_REG_UNIT_SEL 0x3B
#define BNO055_REG_OPR_MODE 0x3D
#define BNO055_REG_PWR_MODE 0x3E
#define BNO055_REG_SYS_TRIGGER 0x3F

#define BNO055_CHIP_ID 0xA0
#define BNO055_MODE_CONFIG 0x00
#define BNO055_MODE_AMG 0x07
#define BNO055_POWER_NORMAL 0x00

#define ACCEL_SCALE_LSB_PER_MS2 100.0f
#define MAG_SCALE_LSB_PER_UT 16.0f
#define GYRO_SCALE_LSB_PER_DPS 16.0f
#define COLLISION_MAG_THRESHOLD_MS2 25.0f
#define COLLISION_DELTA_THRESHOLD_MS2 8.0f
#define SAMPLE_PERIOD_MS 20
#define NORMAL_LOG_PERIOD_MS 1000
#define COLLISION_LOG_COOLDOWN_MS 500

typedef struct {
    float x;
    float y;
    float z;
} vector3_t;

typedef struct {
    vector3_t accel_ms2;
    vector3_t gyro_dps;
    vector3_t mag_ut;
} imu_sample_t;

static esp_err_t bno055_read(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_handle, &reg_addr, 1, data, len,
                                       pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t bno055_write_byte(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, uint8_t data)
{
    uint8_t write_buf[2] = {reg_addr, data};
    return i2c_master_transmit(dev_handle, write_buf, sizeof(write_buf), pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t bno055_set_mode(i2c_master_dev_handle_t dev_handle, uint8_t mode)
{
    esp_err_t ret = bno055_write_byte(dev_handle, BNO055_REG_OPR_MODE, mode);
    if (ret != ESP_OK) {
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(mode == BNO055_MODE_CONFIG ? 25 : 80));
    return ESP_OK;
}

static esp_err_t i2c_add_bno055_device(i2c_master_bus_handle_t bus_handle, uint8_t addr,
                                       i2c_master_dev_handle_t *dev_handle)
{
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    return i2c_master_bus_add_device(bus_handle, &dev_config, dev_handle);
}

static esp_err_t bno055_wait_for_chip_id(i2c_master_dev_handle_t dev_handle)
{
    uint8_t chip_id = 0;

    for (int retry = 0; retry < 20; retry++) {
        esp_err_t ret = bno055_read(dev_handle, BNO055_REG_CHIP_ID, &chip_id, 1);
        if (ret == ESP_OK && chip_id == BNO055_CHIP_ID) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ESP_LOGE(TAG, "BNO055 chip id mismatch, last value: 0x%02X", chip_id);
    return ESP_ERR_NOT_FOUND;
}

static esp_err_t bno055_init(i2c_master_dev_handle_t dev_handle)
{
    ESP_RETURN_ON_ERROR(bno055_wait_for_chip_id(dev_handle), TAG, "BNO055 not found");
    ESP_RETURN_ON_ERROR(bno055_set_mode(dev_handle, BNO055_MODE_CONFIG), TAG, "set config mode failed");
    ESP_RETURN_ON_ERROR(bno055_write_byte(dev_handle, BNO055_REG_PAGE_ID, 0x00), TAG, "set page failed");
    ESP_RETURN_ON_ERROR(bno055_write_byte(dev_handle, BNO055_REG_PWR_MODE, BNO055_POWER_NORMAL), TAG,
                        "set power mode failed");
    ESP_RETURN_ON_ERROR(bno055_write_byte(dev_handle, BNO055_REG_SYS_TRIGGER, 0x00), TAG,
                        "set oscillator failed");
    ESP_RETURN_ON_ERROR(bno055_write_byte(dev_handle, BNO055_REG_UNIT_SEL, 0x00), TAG, "set unit failed");
    ESP_RETURN_ON_ERROR(bno055_set_mode(dev_handle, BNO055_MODE_AMG), TAG, "set amg mode failed");

    return ESP_OK;
}

static esp_err_t bno055_read_vector(i2c_master_dev_handle_t dev_handle, uint8_t reg_addr, float scale, vector3_t *sample)
{
    uint8_t data[6] = {0};
    ESP_RETURN_ON_ERROR(bno055_read(dev_handle, reg_addr, data, sizeof(data)), TAG, "read vector failed");

    int16_t raw_x = (int16_t)((uint16_t)data[1] << 8 | data[0]);
    int16_t raw_y = (int16_t)((uint16_t)data[3] << 8 | data[2]);
    int16_t raw_z = (int16_t)((uint16_t)data[5] << 8 | data[4]);

    sample->x = raw_x / scale;
    sample->y = raw_y / scale;
    sample->z = raw_z / scale;

    return ESP_OK;
}

static esp_err_t bno055_read_imu(i2c_master_dev_handle_t dev_handle, imu_sample_t *sample)
{
    ESP_RETURN_ON_ERROR(bno055_read_vector(dev_handle, BNO055_REG_ACC_DATA_X_LSB, ACCEL_SCALE_LSB_PER_MS2,
                                           &sample->accel_ms2), TAG, "read acceleration failed");
    ESP_RETURN_ON_ERROR(bno055_read_vector(dev_handle, BNO055_REG_GYR_DATA_X_LSB, GYRO_SCALE_LSB_PER_DPS,
                                           &sample->gyro_dps), TAG, "read gyroscope failed");
    ESP_RETURN_ON_ERROR(bno055_read_vector(dev_handle, BNO055_REG_MAG_DATA_X_LSB, MAG_SCALE_LSB_PER_UT,
                                           &sample->mag_ut), TAG, "read magnetometer failed");

    return ESP_OK;
}

static float vector_magnitude_squared(const vector3_t *sample)
{
    return sample->x * sample->x + sample->y * sample->y + sample->z * sample->z;
}

static float vector_delta_squared(const vector3_t *current, const vector3_t *previous)
{
    float dx = current->x - previous->x;
    float dy = current->y - previous->y;
    float dz = current->z - previous->z;
    return dx * dx + dy * dy + dz * dz;
}

static void log_imu_sample(esp_log_level_t level, const char *prefix, const imu_sample_t *sample, float accel_mag,
                           float accel_delta)
{
    ESP_LOG_LEVEL(level, TAG,
                  "%s accel[m/s2] x=%.2f y=%.2f z=%.2f mag=%.2f delta=%.2f | gyro[dps] x=%.2f y=%.2f z=%.2f | mag[uT] x=%.2f y=%.2f z=%.2f",
                  prefix, sample->accel_ms2.x, sample->accel_ms2.y, sample->accel_ms2.z, accel_mag, accel_delta,
                  sample->gyro_dps.x, sample->gyro_dps.y, sample->gyro_dps.z, sample->mag_ut.x, sample->mag_ut.y,
                  sample->mag_ut.z);
}

static void collision_detection_loop(i2c_master_dev_handle_t dev_handle)
{
    imu_sample_t current = {0};
    vector3_t previous_accel = {0};
    bool has_previous = false;
    TickType_t last_normal_log_tick = 0;
    TickType_t last_collision_log_tick = 0;
    const float mag_threshold_sq = COLLISION_MAG_THRESHOLD_MS2 * COLLISION_MAG_THRESHOLD_MS2;
    const float delta_threshold_sq = COLLISION_DELTA_THRESHOLD_MS2 * COLLISION_DELTA_THRESHOLD_MS2;

    while (true) {
        if (bno055_read_imu(dev_handle, &current) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        float mag_sq = vector_magnitude_squared(&current.accel_ms2);
        float delta_sq = has_previous ? vector_delta_squared(&current.accel_ms2, &previous_accel) : 0.0f;
        bool collision = mag_sq >= mag_threshold_sq || delta_sq >= delta_threshold_sq;
        float accel_mag = sqrtf(mag_sq);
        float accel_delta = sqrtf(delta_sq);

        TickType_t now = xTaskGetTickCount();
        if (collision) {
            if (now - last_collision_log_tick >= pdMS_TO_TICKS(COLLISION_LOG_COOLDOWN_MS)) {
                log_imu_sample(ESP_LOG_WARN, "COLLISION", &current, accel_mag, accel_delta);
                last_collision_log_tick = now;
            }
        } else if (now - last_normal_log_tick >= pdMS_TO_TICKS(NORMAL_LOG_PERIOD_MS)) {
            log_imu_sample(ESP_LOG_INFO, "imu", &current, accel_mag, accel_delta);
            last_normal_log_tick = now;
        }

        previous_accel = current.accel_ms2;
        has_previous = true;
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_PERIOD_MS));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting BNO055 collision detector: SDA=%d SCL=%d", I2C_MASTER_SDA_IO, I2C_MASTER_SCL_IO);

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_PORT,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    i2c_master_bus_handle_t bus_handle = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    i2c_master_dev_handle_t dev_handle = NULL;
    uint8_t bno055_addr = BNO055_ADDR_PRIMARY;
    ESP_ERROR_CHECK(i2c_add_bno055_device(bus_handle, bno055_addr, &dev_handle));

    esp_err_t ret = bno055_init(dev_handle);
    if (ret != ESP_OK) {
        ESP_ERROR_CHECK(i2c_master_bus_rm_device(dev_handle));
        bno055_addr = BNO055_ADDR_SECONDARY;
        ESP_LOGW(TAG, "Retrying BNO055 at secondary I2C address 0x%02X", bno055_addr);
        ESP_ERROR_CHECK(i2c_add_bno055_device(bus_handle, bno055_addr, &dev_handle));
        ESP_ERROR_CHECK(bno055_init(dev_handle));
    }

    ESP_LOGI(TAG, "BNO055 ready at address 0x%02X", bno055_addr);
    ESP_LOGI(TAG, "Collision thresholds: magnitude %.2f m/s^2, delta %.2f m/s^2", COLLISION_MAG_THRESHOLD_MS2,
             COLLISION_DELTA_THRESHOLD_MS2);

    collision_detection_loop(dev_handle);
}
