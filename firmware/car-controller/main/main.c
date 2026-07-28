#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "vl53l0x.h"
#include "ina226.h"
#include "remote_debug.h"

static const char *TAG = "robot";

static i2c_master_dev_handle_t s_bno_dev = NULL;
static i2c_master_bus_handle_t s_i2c_bus = NULL;
static uint8_t s_ina_addr = 0;
static vl53l0x_t s_front = { .dev = NULL, .stop_variable = 0 };
static vl53l0x_t s_rear = { .dev = NULL, .stop_variable = 0 };
static bool s_front_ok = false;
static bool s_rear_ok = false;
static SemaphoreHandle_t s_motion_mutex = NULL;
static volatile bool s_explore_active = false;
static volatile bool s_move_abort = false;
static volatile int s_moving_dir = 0;
static volatile uint16_t s_front_live = 0xFFFF;
static volatile uint16_t s_rear_live = 0xFFFF;

static SemaphoreHandle_t s_gps_mutex = NULL;
static volatile bool gps_has_data = false;
static volatile bool gps_has_fix = false;
static int gps_sats = 0;
static double gps_lat = 0.0;
static double gps_lon = 0.0;
static char gps_last_line[96] = {0};

#define I2C_MASTER_PORT        I2C_NUM_0
#define I2C_MASTER_SDA_IO      GPIO_NUM_1
#define I2C_MASTER_SCL_IO      GPIO_NUM_2
#define I2C_MASTER_FREQ_HZ     100000
#define I2C_MASTER_TIMEOUT_MS  1000

#define BNO055_ADDR_PRIMARY    0x28
#define BNO055_ADDR_SECONDARY  0x29
#define BNO055_REG_CHIP_ID     0x00
#define BNO055_REG_PAGE_ID     0x07
#define BNO055_REG_ACC_DATA    0x08
#define BNO055_REG_MAG_DATA    0x0E
#define BNO055_REG_GYR_DATA    0x14
#define BNO055_REG_EULER_DATA  0x1A
#define BNO055_REG_LINACCEL    0x28
#define BNO055_REG_CALIB_STAT  0x35
#define BNO055_REG_UNIT_SEL    0x3B
#define BNO055_REG_OPR_MODE    0x3D
#define BNO055_REG_PWR_MODE    0x3E
#define BNO055_REG_SYS_TRIGGER 0x3F
#define BNO055_CHIP_ID         0xA0
#define BNO055_MODE_CONFIG     0x00
#define BNO055_MODE_IMUPLUS    0x08
#define BNO055_MODE_NDOF       0x0C
#define BNO055_POWER_NORMAL    0x00

#define VL53L0X_ADDR_DEFAULT   0x29
#define VL53L0X_ADDR_FRONT     0x30
#define VL53L0X_REAR_XSHUT     GPIO_NUM_38

#define CMD_UART1_TX           GPIO_NUM_4
#define CMD_UART1_RX           GPIO_NUM_3

#define GPS_UART_NUM           UART_NUM_2
#define GPS_UART_TX            GPIO_NUM_42
#define GPS_UART_RX            GPIO_NUM_21
#define GPS_BAUD_RATE          9600

#define ACCEL_SCALE_LSB_PER_MS2  100.0f
#define MAG_SCALE_LSB_PER_UT     16.0f
#define GYRO_SCALE_LSB_PER_DPS   16.0f
#define EULER_SCALE_LSB_PER_DEG  16.0f
#define LINACCEL_SCALE_LSB_PER_MS2 100.0f

#define LEDC_MODE           LEDC_LOW_SPEED_MODE
#define LEDC_TIMER          LEDC_TIMER_0
#define LEDC_FREQ_HZ        20000
#define LEDC_RESOLUTION     LEDC_TIMER_10_BIT
#define LEDC_DUTY_MAX       1023

#define SERVO_TIMER         LEDC_TIMER_1
#define SERVO_FREQ_HZ       50
#define SERVO_RESOLUTION    LEDC_TIMER_14_BIT
#define SERVO_DUTY_MAX      16383
#define SERVO_PERIOD_US     20000
#define SERVO_MIN_PULSE_US  500
#define SERVO_MAX_PULSE_US  2500
#define SERVO_H_GPIO        GPIO_NUM_13
#define SERVO_V_GPIO        GPIO_NUM_14
#define SERVO_H_CHANNEL     LEDC_CHANNEL_4
#define SERVO_V_CHANNEL     LEDC_CHANNEL_5

#define MIN(a, b)           ((a) < (b) ? (a) : (b))
#define MAX(a, b)           ((a) > (b) ? (a) : (b))

#define DIAG_MODE 1

#define CRUISE_DUTY_PCT     60
#define CRUISE_DUTY         (LEDC_DUTY_MAX * CRUISE_DUTY_PCT / 100)
#define SPEED_MM_PER_SEC    300
#define BRAKE_MS            150
#define STOP_MS             800

#define SPIN_DUTY_PCT       50
#define SPIN_DUTY           (LEDC_DUTY_MAX * SPIN_DUTY_PCT / 100)
#define SPIN_MS             800

#define AUTO_STEP_MM        1500
#define AUTO_SAFE_MM        150
#define AUTO_SAMPLE_MS      50
#define COLLISION_MAG_MS2   25.0f
#define COLLISION_DELTA_MS2 8.0f
#define DEAD_END_MM         150
#define TURN_DUTY_PCT       40
#define TURN_DUTY           (LEDC_DUTY_MAX * TURN_DUTY_PCT / 100)
#define TURN_SAMPLE_MS      12
#define SAFE_MM             200
#define EMERGENCY_MM        120
#define TURN_CLEAR_MM       200
#define BACKOFF_MM          150
#define SENSOR_TASK_MS      50
#define TURN_DEG_DEFAULT    90

typedef enum {
    MOTOR_LF = 0,
    MOTOR_LB,
    MOTOR_RF,
    MOTOR_RB,
    MOTOR_COUNT
} motor_id_t;

typedef struct {
    int in1;
    int in2;
    ledc_channel_t channel;
    int invert;
} motor_t;

static const motor_t motors[MOTOR_COUNT] = {
    [MOTOR_LF] = { .in1 = GPIO_NUM_5,  .in2 = GPIO_NUM_6,  .channel = LEDC_CHANNEL_0, .invert = +1 },
    [MOTOR_LB] = { .in1 = GPIO_NUM_15, .in2 = GPIO_NUM_16, .channel = LEDC_CHANNEL_1, .invert = +1 },
    [MOTOR_RF] = { .in1 = GPIO_NUM_18, .in2 = GPIO_NUM_8,  .channel = LEDC_CHANNEL_2, .invert = -1 },
    [MOTOR_RB] = { .in1 = GPIO_NUM_10, .in2 = GPIO_NUM_11, .channel = LEDC_CHANNEL_3, .invert = -1 },
};

typedef enum {
    SERVO_HORIZONTAL = 0,
    SERVO_VERTICAL,
    SERVO_COUNT
} servo_id_t;

static const ledc_channel_t servo_channels[SERVO_COUNT] = {
    [SERVO_HORIZONTAL] = SERVO_H_CHANNEL,
    [SERVO_VERTICAL] = SERVO_V_CHANNEL,
};

static int servo_angles[SERVO_COUNT] = { 90, 90 };

static void dir_pins_init(void)
{
    gpio_config_t conf = {
        .pin_bit_mask = 0,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    for (int i = 0; i < MOTOR_COUNT; i++) {
        conf.pin_bit_mask |= (1ULL << motors[i].in1);
        conf.pin_bit_mask |= (1ULL << motors[i].in2);
    }
    ESP_ERROR_CHECK(gpio_config(&conf));

    for (int i = 0; i < MOTOR_COUNT; i++) {
        gpio_set_level(motors[i].in1, 0);
        gpio_set_level(motors[i].in2, 0);
    }
}

static void pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = LEDC_RESOLUTION,
        .timer_num = LEDC_TIMER,
        .freq_hz = LEDC_FREQ_HZ,
        .clk_cfg = LEDC_USE_APB_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    static const int pwm_gpios[MOTOR_COUNT] = {
        GPIO_NUM_7, GPIO_NUM_17, GPIO_NUM_9, GPIO_NUM_12
    };
    for (int i = 0; i < MOTOR_COUNT; i++) {
        ledc_channel_config_t ch_cfg = {
            .speed_mode = LEDC_MODE,
            .channel = motors[i].channel,
            .timer_sel = LEDC_TIMER,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = pwm_gpios[i],
            .duty = 0,
            .hpoint = 0,
            .flags = { .output_invert = 0 },
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }
}

static uint32_t servo_angle_to_duty(int angle)
{
    angle = MAX(0, MIN(angle, 180));
    uint32_t pulse_us = SERVO_MIN_PULSE_US +
                        (uint32_t)angle * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) / 180;
    return (pulse_us * SERVO_DUTY_MAX + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
}

static void servo_set_angle(servo_id_t id, int angle)
{
    angle = MAX(0, MIN(angle, 180));
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_MODE, servo_channels[id], servo_angle_to_duty(angle)));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_MODE, servo_channels[id]));
    servo_angles[id] = angle;
}

static void servo_pwm_init(void)
{
    ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_MODE,
        .duty_resolution = SERVO_RESOLUTION,
        .timer_num = SERVO_TIMER,
        .freq_hz = SERVO_FREQ_HZ,
        .clk_cfg = LEDC_USE_APB_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer_cfg));

    const int gpios[SERVO_COUNT] = { SERVO_H_GPIO, SERVO_V_GPIO };
    for (int i = 0; i < SERVO_COUNT; i++) {
        ledc_channel_config_t ch_cfg = {
            .speed_mode = LEDC_MODE,
            .channel = servo_channels[i],
            .timer_sel = SERVO_TIMER,
            .intr_type = LEDC_INTR_DISABLE,
            .gpio_num = gpios[i],
            .duty = 0,
            .hpoint = 0,
            .flags = { .output_invert = 0 },
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }

    ESP_LOGI(TAG, "centering horizontal servo");
    servo_set_angle(SERVO_HORIZONTAL, 90);
    vTaskDelay(pdMS_TO_TICKS(500));
    ESP_LOGI(TAG, "centering vertical servo");
    servo_set_angle(SERVO_VERTICAL, 90);
    vTaskDelay(pdMS_TO_TICKS(700));
}

static void __attribute__((unused)) servo_move_slow(servo_id_t id, int target)
{
    target = MAX(0, MIN(target, 180));
    int step = target >= servo_angles[id] ? 1 : -1;
    while (servo_angles[id] != target) {
        servo_set_angle(id, servo_angles[id] + step);
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

static void motor_set_raw(const motor_t *m, int speed)
{
    uint32_t duty;
    if (speed > 0) {
        gpio_set_level(m->in1, 1);
        gpio_set_level(m->in2, 0);
        duty = MIN(speed, LEDC_DUTY_MAX);
    } else if (speed < 0) {
        gpio_set_level(m->in1, 0);
        gpio_set_level(m->in2, 1);
        duty = MIN(-speed, LEDC_DUTY_MAX);
    } else {
        gpio_set_level(m->in1, 0);
        gpio_set_level(m->in2, 0);
        duty = 0;
    }
    ledc_set_duty(LEDC_MODE, m->channel, duty);
    ledc_update_duty(LEDC_MODE, m->channel);
}

static void motor_run(motor_id_t id, int car_speed)
{
    const motor_t *m = &motors[id];
    motor_set_raw(m, car_speed * m->invert);
}

static void car_set(int car_speed)
{
    s_moving_dir = (car_speed > 0) ? +1 : ((car_speed < 0) ? -1 : 0);
    for (int i = 0; i < MOTOR_COUNT; i++) {
        motor_run(i, car_speed);
    }
}

static inline void car_stop(void)
{
    car_set(0);
}

static void spin_set(int spin_speed)
{
    motor_run(MOTOR_LF, +spin_speed);
    motor_run(MOTOR_LB, +spin_speed);
    motor_run(MOTOR_RF, -spin_speed);
    motor_run(MOTOR_RB, -spin_speed);
}

static void car_brake(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        const motor_t *m = &motors[i];
        gpio_set_level(m->in1, 1);
        gpio_set_level(m->in2, 1);
        ledc_set_duty(LEDC_MODE, m->channel, LEDC_DUTY_MAX);
        ledc_update_duty(LEDC_MODE, m->channel);
    }
}

static esp_err_t bno055_read_vec(i2c_master_dev_handle_t dev, uint8_t reg, float scale, float *x, float *y, float *z);

static void move_mm(int distance_mm)
{
    int abs_mm = (distance_mm >= 0) ? distance_mm : -distance_mm;
    bool fwd = (distance_mm >= 0);
    int speed = fwd ? CRUISE_DUTY : -CRUISE_DUTY;
    int traveled = 0;
    s_move_abort = false;
    ESP_LOGI(TAG, "move %+dmm (safe)", distance_mm);
    car_set(speed);
    float px = 0, py = 0, pz = 0;
    bool have_prev = false;
    while (!s_move_abort) {
        vTaskDelay(pdMS_TO_TICKS(AUTO_SAMPLE_MS));
        traveled += SPEED_MM_PER_SEC * AUTO_SAMPLE_MS / 1000;

        uint16_t d = fwd ? s_front_live : s_rear_live;
        if (d != 0xFFFF && d < SAFE_MM) {
            ESP_LOGI(TAG, "move: %s obstacle %umm, stop", fwd ? "front" : "rear", (unsigned)d);
            break;
        }
        float ax = 0, ay = 0, az = 0;
        if (bno055_read_vec(s_bno_dev, BNO055_REG_ACC_DATA, ACCEL_SCALE_LSB_PER_MS2, &ax, &ay, &az) == ESP_OK) {
            float mag = sqrtf(ax * ax + ay * ay + az * az);
            if (mag > COLLISION_MAG_MS2) {
                ESP_LOGW(TAG, "move: bump (mag=%.1f)", mag);
                break;
            }
            if (have_prev) {
                float dx = ax - px, dy = ay - py, dz = az - pz;
                if (sqrtf(dx * dx + dy * dy + dz * dz) > COLLISION_DELTA_MS2) {
                    ESP_LOGW(TAG, "move: bump (delta)");
                    break;
                }
            }
            px = ax; py = ay; pz = az;
            have_prev = true;
        }

        if (traveled >= abs_mm) break;
    }
    car_brake();
    vTaskDelay(pdMS_TO_TICKS(BRAKE_MS));
    car_stop();
}

static void __attribute__((unused)) spin_for_ms(int spin_speed, uint32_t ms, const char *label)
{
    ESP_LOGI(TAG, "spin %s (%lu ms, duty %d%%)", label, (unsigned long)ms, SPIN_DUTY_PCT);
    spin_set(spin_speed);
    vTaskDelay(pdMS_TO_TICKS(ms));
    car_brake();
    vTaskDelay(pdMS_TO_TICKS(BRAKE_MS));
    car_stop();
}

static esp_err_t bno055_read(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, data, len, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t bno055_write_byte(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
}

static esp_err_t __attribute__((unused)) bno055_read_vec(i2c_master_dev_handle_t dev, uint8_t reg, float scale, float *x, float *y, float *z)
{
    uint8_t d[6] = { 0 };
    esp_err_t ret = bno055_read(dev, reg, d, sizeof(d));
    if (ret != ESP_OK) {
        return ret;
    }
    *x = (int16_t)((uint16_t)d[1] << 8 | d[0]) / scale;
    *y = (int16_t)((uint16_t)d[3] << 8 | d[2]) / scale;
    *z = (int16_t)((uint16_t)d[5] << 8 | d[4]) / scale;
    return ESP_OK;
}

static esp_err_t i2c_scan(i2c_master_bus_handle_t bus)
{
    ESP_LOGI(TAG, "scanning I2C bus ...");
    int found = 0;
    for (uint16_t addr = 0x03; addr <= 0x77; addr++) {
        if (i2c_master_probe(bus, addr, I2C_MASTER_TIMEOUT_MS) == ESP_OK) {
            ESP_LOGI(TAG, "  found device at 0x%02X", addr);
            if (addr >= 0x40 && addr <= 0x4F && s_ina_addr == 0) {
                s_ina_addr = (uint8_t)addr;
            }
            found++;
        }
    }
    if (found == 0) {
        ESP_LOGE(TAG, "no I2C device found");
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "scan done, %d device(s)", found);
    return ESP_OK;
}

static esp_err_t bno055_init(i2c_master_dev_handle_t dev)
{
    uint8_t chip_id = 0;
    for (int retry = 0; retry < 20; retry++) {
        if (bno055_read(dev, BNO055_REG_CHIP_ID, &chip_id, 1) == ESP_OK && chip_id == BNO055_CHIP_ID) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (chip_id != BNO055_CHIP_ID) {
        ESP_LOGE(TAG, "BNO055 chip id mismatch: 0x%02X (expect 0xA0)", chip_id);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "BNO055 chip id OK (0xA0)");

    bno055_write_byte(dev, BNO055_REG_OPR_MODE, BNO055_MODE_CONFIG);
    vTaskDelay(pdMS_TO_TICKS(25));
    bno055_write_byte(dev, BNO055_REG_PAGE_ID, 0x00);
    bno055_write_byte(dev, BNO055_REG_PWR_MODE, BNO055_POWER_NORMAL);
    bno055_write_byte(dev, BNO055_REG_SYS_TRIGGER, 0x20);
    vTaskDelay(pdMS_TO_TICKS(650));
    bno055_write_byte(dev, BNO055_REG_UNIT_SEL, 0x00);
    bno055_write_byte(dev, BNO055_REG_OPR_MODE, BNO055_MODE_IMUPLUS);
    vTaskDelay(pdMS_TO_TICKS(30));
    ESP_LOGI(TAG, "BNO055 set to IMUPLUS fusion mode (acc+gyro, no magnetometer)");
    return ESP_OK;
}

static void __attribute__((unused)) bno055_print_calib(i2c_master_dev_handle_t dev)
{
    uint8_t c = 0;
    if (bno055_read(dev, BNO055_REG_CALIB_STAT, &c, 1) != ESP_OK) {
        return;
    }
    ESP_LOGI(TAG, "calib  sys=%d gyro=%d acc=%d mag=%d",
             (c >> 6) & 0x03, (c >> 4) & 0x03, (c >> 2) & 0x03, c & 0x03);
}

static void cmd_query_distance(char *reply, size_t reply_len)
{
    uint16_t f = s_front_live;
    uint16_t r = s_rear_live;
    snprintf(reply, reply_len, "DIST front=%u rear=%u",
             f != 0xFFFF ? (unsigned)f : 0,
             r != 0xFFFF ? (unsigned)r : 0);
}

static uint16_t read_front_mm(void)
{
    return s_front_live;
}

static uint16_t __attribute__((unused)) read_rear_mm(void)
{
    return s_rear_live;
}

static bool read_heading(float *heading)
{
    float r, p;
    return bno055_read_vec(s_bno_dev, BNO055_REG_EULER_DATA, EULER_SCALE_LSB_PER_DEG, heading, &r, &p) == ESP_OK;
}

static void auto_forward_once(int max_mm, int *traveled_mm, char *reason, size_t reason_len)
{
    *traveled_mm = 0;
    snprintf(reason, reason_len, "reached");
    s_move_abort = false;
    car_set(CRUISE_DUTY);
    float px = 0, py = 0, pz = 0;
    bool have_prev = false;
    while (s_explore_active && !s_move_abort) {
        vTaskDelay(pdMS_TO_TICKS(AUTO_SAMPLE_MS));
        *traveled_mm += SPEED_MM_PER_SEC * AUTO_SAMPLE_MS / 1000;

        uint16_t f = read_front_mm();
        if (f != 0xFFFF && f < AUTO_SAFE_MM) {
            snprintf(reason, reason_len, "obstacle");
            break;
        }
        float ax = 0, ay = 0, az = 0;
        if (bno055_read_vec(s_bno_dev, BNO055_REG_ACC_DATA, ACCEL_SCALE_LSB_PER_MS2, &ax, &ay, &az) == ESP_OK) {
            float mag = sqrtf(ax * ax + ay * ay + az * az);
            if (mag > COLLISION_MAG_MS2) {
                snprintf(reason, reason_len, "bump");
                break;
            }
            if (have_prev) {
                float dx = ax - px, dy = ay - py, dz = az - pz;
                float delta = sqrtf(dx * dx + dy * dy + dz * dz);
                if (delta > COLLISION_DELTA_MS2) {
                    snprintf(reason, reason_len, "bump");
                    break;
                }
            }
            px = ax; py = ay; pz = az;
            have_prev = true;
        }

        if (*traveled_mm >= max_mm) {
            snprintf(reason, reason_len, "reached");
            break;
        }
    }
    car_brake();
    vTaskDelay(pdMS_TO_TICKS(BRAKE_MS));
    car_stop();
}

static void scan_directions(int *best_angle, int *best_score, int *min_front)
{
    static const int angles[] = {30, 60, 90, 120, 150};
    *best_angle = 90;
    *best_score = 0;
    *min_front = 0xFFFF;
    for (size_t i = 0; i < sizeof(angles) / sizeof(angles[0]) && s_explore_active; i++) {
        servo_move_slow(SERVO_HORIZONTAL, angles[i]);
        vTaskDelay(pdMS_TO_TICKS(180));
        if (!s_explore_active) break;
        int score = 0;
        for (int s = 0; s < 2; s++) {
            uint16_t d = read_front_mm();
            if (d != 0xFFFF) {
                if (d < *min_front) *min_front = d;
                if (d >= 8000) {
                    score = 9999;
                    break;
                } else if (d > score) {
                    score = d;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(40));
        }
        if (score > *best_score) {
            *best_score = score;
            *best_angle = angles[i];
        }
    }
    servo_move_slow(SERVO_HORIZONTAL, 90);
}

static bool turn_by_heading(int delta_deg)
{
    if (delta_deg == 0) return false;
    s_move_abort = false;
    float h0 = 0;
    if (!read_heading(&h0)) return false;
    int speed = (delta_deg < 0) ? -TURN_DUTY : +TURN_DUTY;
    spin_set(speed);
    float target = (delta_deg < 0) ? -(float)delta_deg : (float)delta_deg;
    if (target > 180.0f) target = 180.0f;
    bool bumped = false;
    while (!s_move_abort) {
        vTaskDelay(pdMS_TO_TICKS(TURN_SAMPLE_MS));
        float ax = 0, ay = 0, az = 0;
        if (bno055_read_vec(s_bno_dev, BNO055_REG_ACC_DATA, ACCEL_SCALE_LSB_PER_MS2, &ax, &ay, &az) == ESP_OK) {
            if (sqrtf(ax * ax + ay * ay + az * az) > COLLISION_MAG_MS2) {
                bumped = true;
                break;
            }
        }
        float h = 0;
        if (!read_heading(&h)) continue;
        float d = fabsf(h - h0);
        if (d > 180.0f) d = 360.0f - d;
        if (d >= target) break;
    }
    car_brake();
    vTaskDelay(pdMS_TO_TICKS(BRAKE_MS));
    car_stop();
    if (bumped) ESP_LOGW(TAG, "turn: bump detected while turning");
    return bumped;
}

static void explore_task(void *arg)
{
    while (1) {
        if (!s_explore_active) {
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        xSemaphoreTake(s_motion_mutex, portMAX_DELAY);

        servo_move_slow(SERVO_HORIZONTAL, 90);
        servo_move_slow(SERVO_VERTICAL, 90);
        vTaskDelay(pdMS_TO_TICKS(300));
        if (!s_explore_active) {
            xSemaphoreGive(s_motion_mutex);
            continue;
        }

        int traveled = 0;
        char reason[16] = {0};
        auto_forward_once(AUTO_STEP_MM, &traveled, reason, sizeof(reason));
        ESP_LOGI(TAG, "explore: forward %dmm reason=%s", traveled, reason);
        if (!s_explore_active) {
            xSemaphoreGive(s_motion_mutex);
            continue;
        }

        if (strcmp(reason, "reached") == 0) {
            xSemaphoreGive(s_motion_mutex);
            vTaskDelay(pdMS_TO_TICKS(150));
            continue;
        }

        int best_angle = 90, best_score = 0, min_front = 0xFFFF;
        scan_directions(&best_angle, &best_score, &min_front);
        vTaskDelay(pdMS_TO_TICKS(200));
        uint16_t rear_d = s_rear_live;
        bool cramped = (min_front != 0xFFFF && min_front < TURN_CLEAR_MM) ||
                       (rear_d != 0xFFFF && rear_d < TURN_CLEAR_MM);
        ESP_LOGI(TAG, "explore: scan best angle=%d score=%d min_front=%d rear=%u cramped=%d",
                 best_angle, best_score, min_front, rear_d != 0xFFFF ? (unsigned)rear_d : 0, cramped);
        if (!s_explore_active) {
            xSemaphoreGive(s_motion_mutex);
            continue;
        }

        if (cramped) {
            ESP_LOGI(TAG, "explore: cramped -> back off %dmm", BACKOFF_MM);
            move_mm(-BACKOFF_MM);
        }

        if (best_score < DEAD_END_MM) {
            ESP_LOGI(TAG, "explore: dead-end -> turn 180");
            if (turn_by_heading(180)) {
                move_mm(-BACKOFF_MM);
            }
        } else {
            int turn = 90 - best_angle;
            ESP_LOGI(TAG, "explore: turn %d deg", turn);
            if (turn_by_heading(turn)) {
                ESP_LOGI(TAG, "explore: bumped while turning -> back off");
                move_mm(-BACKOFF_MM);
            }
        }

        xSemaphoreGive(s_motion_mutex);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
}

static void sensor_task(void *arg)
{
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(SENSOR_TASK_MS));
        uint16_t f = s_front_ok ? vl53l0x_read_range_single_mm(&s_front) : 0xFFFF;
        uint16_t r = s_rear_ok ? vl53l0x_read_range_single_mm(&s_rear) : 0xFFFF;
        s_front_live = f;
        s_rear_live = r;
        if (s_moving_dir > 0 && f != 0xFFFF && f < EMERGENCY_MM) {
            ESP_LOGW(TAG, "emergency: front %umm while moving fwd", (unsigned)f);
            s_move_abort = true;
        }
        if (s_moving_dir < 0 && r != 0xFFFF && r < EMERGENCY_MM) {
            ESP_LOGW(TAG, "emergency: rear %umm while moving back", (unsigned)r);
            s_move_abort = true;
        }
    }
}

static void gps_field(const char *s, int idx, char *out, int outlen)
{
    int cur = 0;
    out[0] = 0;
    while (cur < idx && *s) {
        if (*s == ',') cur++;
        s++;
    }
    int n = 0;
    while (*s && *s != ',' && *s != '*' && n < outlen - 1) {
        out[n++] = *s++;
    }
    out[n] = 0;
}

static double nmea_to_deg(const char *val, char hemi)
{
    if (val[0] == 0) return 0.0;
    double raw = atof(val);
    int deg = (int)(raw / 100.0);
    double minutes = raw - deg * 100.0;
    double d = deg + minutes / 60.0;
    if (hemi == 'S' || hemi == 'W') d = -d;
    return d;
}

static void gps_parse_line(const char *line)
{
    if (strstr(line, "RMC") != NULL) {
        char status[4] = {0}, lat[16], ns[4], lon[16], ew[4];
        gps_field(line, 2, status, sizeof(status));
        gps_field(line, 3, lat, sizeof(lat));
        gps_field(line, 4, ns, sizeof(ns));
        gps_field(line, 5, lon, sizeof(lon));
        gps_field(line, 6, ew, sizeof(ew));
        if (status[0] == 'A') {
            gps_has_fix = true;
            gps_lat = nmea_to_deg(lat, ns[0]);
            gps_lon = nmea_to_deg(lon, ew[0]);
        } else {
            gps_has_fix = false;
        }
    } else if (strstr(line, "GGA") != NULL) {
        char q[4] = {0}, sats[4] = {0}, lat[16], ns[4], lon[16], ew[4];
        gps_field(line, 6, q, sizeof(q));
        gps_field(line, 7, sats, sizeof(sats));
        gps_field(line, 2, lat, sizeof(lat));
        gps_field(line, 3, ns, sizeof(ns));
        gps_field(line, 4, lon, sizeof(lon));
        gps_field(line, 5, ew, sizeof(ew));
        if (q[0] != 0 && q[0] != '0') {
            gps_has_fix = true;
            gps_lat = nmea_to_deg(lat, ns[0]);
            gps_lon = nmea_to_deg(lon, ew[0]);
        }
        gps_sats = atoi(sats);
    }
}

static void gps_task(void *arg)
{
    char line[160];
    int pos = 0;
    while (1) {
        uint8_t ch = 0;
        int n = uart_read_bytes(GPS_UART_NUM, &ch, 1, pdMS_TO_TICKS(200));
        if (n <= 0) continue;
        if (ch == '$') {
            pos = 0;
            line[pos++] = ch;
        } else if (ch == '\n') {
            if (pos > 0) {
                line[pos] = 0;
                if (s_gps_mutex) xSemaphoreTake(s_gps_mutex, portMAX_DELAY);
                gps_has_data = true;
                strncpy(gps_last_line, line, sizeof(gps_last_line) - 1);
                gps_last_line[sizeof(gps_last_line) - 1] = 0;
                gps_parse_line(line);
                if (s_gps_mutex) xSemaphoreGive(s_gps_mutex);
            }
            pos = 0;
        } else {
            if (pos < (int)sizeof(line) - 1) line[pos++] = ch;
        }
    }
}

static void execute_command(const char *line, char *reply, size_t reply_len)
{
    char cmd = toupper((unsigned char)line[0]);
    int arg = -1;
    const char *p = line + 1;
    while (*p == ' ' || *p == ':') p++;
    if (*p >= '0' && *p <= '9') {
        arg = atoi(p);
    }

    if (s_motion_mutex) {
        xSemaphoreTake(s_motion_mutex, portMAX_DELAY);
    }
    switch (cmd) {
    case 'F':
        move_mm(arg > 0 ? arg : 150);
        snprintf(reply, reply_len, "OK forward %dmm", arg > 0 ? arg : 150);
        break;
    case 'B':
        move_mm(arg > 0 ? -arg : -150);
        snprintf(reply, reply_len, "OK backward %dmm", arg > 0 ? arg : 150);
        break;
    case 'L': {
        int deg = (arg > 0) ? arg : TURN_DEG_DEFAULT;
        if (deg > 180) deg = 180;
        turn_by_heading(-deg);
        snprintf(reply, reply_len, "OK left %d deg", deg);
        break;
    }
    case 'R': {
        int deg = (arg > 0) ? arg : TURN_DEG_DEFAULT;
        if (deg > 180) deg = 180;
        turn_by_heading(+deg);
        snprintf(reply, reply_len, "OK right %d deg", deg);
        break;
    }
    case 'S':
        s_move_abort = true;
        car_brake();
        vTaskDelay(pdMS_TO_TICKS(BRAKE_MS));
        car_stop();
        snprintf(reply, reply_len, "OK stop");
        break;
    case 'P': {
        int a = (arg >= 0) ? arg : 90;
        servo_move_slow(SERVO_HORIZONTAL, a);
        snprintf(reply, reply_len, "OK pan %d deg", a);
        break;
    }
    case 'T': {
        int a = (arg >= 0) ? arg : 90;
        servo_move_slow(SERVO_VERTICAL, 180 - a);
        snprintf(reply, reply_len, "OK tilt %d deg", a);
        break;
    }
    case 'C':
        servo_move_slow(SERVO_HORIZONTAL, 90);
        servo_move_slow(SERVO_VERTICAL, 90);
        snprintf(reply, reply_len, "OK head centered");
        break;
    case 'D':
        cmd_query_distance(reply, reply_len);
        break;
    case 'I': {
        static const struct { uint8_t addr; const char *name; } devs[] = {
            {0x28, "BNO055"}, {0x29, "VL53rear"}, {0x30, "VL53front"},
            {0x40, "INA226a"}, {0x44, "INA226b"}
        };
        char *p = reply; size_t left = reply_len;
        int wn = snprintf(p, left, "I2C:"); p += wn; left -= wn;
        for (size_t i = 0; i < sizeof(devs) / sizeof(devs[0]) && left > 10; i++) {
            i2c_master_dev_handle_t tmp = NULL;
            i2c_device_config_t cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = devs[i].addr,
                .scl_speed_hz = 100000,
            };
            bool ok = false;
            if (i2c_master_bus_add_device(s_i2c_bus, &cfg, &tmp) == ESP_OK && tmp) {
                uint8_t reg = 0x00, val = 0;
                ok = (i2c_master_transmit_receive(tmp, &reg, 1, &val, 1, pdMS_TO_TICKS(40)) == ESP_OK);
                i2c_master_bus_rm_device(tmp);
            }
            wn = snprintf(p, left, " %s@0x%02X=%s", devs[i].name, devs[i].addr, ok ? "OK" : "X");
            p += wn; left -= wn;
        }
        break;
    }
    case 'V': {
        float v = ina226_voltage_v();
        int pct = ina226_battery_pct();
        float a = ina226_current_a();
        if (v < 0) {
            snprintf(reply, reply_len, "BATT INA226 not ready");
        } else {
            snprintf(reply, reply_len, "BATT %.2fV %d%% I=%.2fA", v, pct, a);
        }
        break;
    }
    case 'J': {
        int ok = 0;
        float vmin = 99, vmax = 0, vsum = 0, imax = 0;
        car_set(CRUISE_DUTY);
        vTaskDelay(pdMS_TO_TICKS(200));
        for (int i = 0; i < 10; i++) {
            float v = ina226_voltage_v();
            float a = ina226_current_a();
            if (v > 0) {
                ok++;
                vsum += v;
                if (v < vmin) vmin = v;
                if (v > vmax) vmax = v;
                ESP_LOGI(TAG, "J[%d] V=%.2f I=%.3f", i, v, a);
            }
            if (a > imax) imax = a;
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        car_stop();
        snprintf(reply, reply_len, "INA test(motor on): %d/10 V avg=%.2f range=%.2f-%.2f Imax=%.3fA",
                 ok, ok > 0 ? vsum / ok : 0, ok > 0 ? vmin : 0, ok > 0 ? vmax : 0, imax);
        break;
    }
    case 'K':
        ina226_debug(reply, reply_len);
        break;
    case 'N': {
        uint8_t c = 0;
        bno055_read(s_bno_dev, BNO055_REG_CALIB_STAT, &c, 1);
        int sys = (c >> 6) & 0x03, gyr = (c >> 4) & 0x03, acc = (c >> 2) & 0x03, mag = c & 0x03;
        float h = 0, rr = 0, pp = 0;
        bno055_read_vec(s_bno_dev, BNO055_REG_EULER_DATA, EULER_SCALE_LSB_PER_DEG, &h, &rr, &pp);
        float ax = 0, ay = 0, az = 0;
        bno055_read_vec(s_bno_dev, BNO055_REG_ACC_DATA, ACCEL_SCALE_LSB_PER_MS2, &ax, &ay, &az);
        float am = sqrtf(ax * ax + ay * ay + az * az);
        snprintf(reply, reply_len,
                 "BNO calib sys=%d gyro=%d acc=%d mag=%d | head=%.0f roll=%.0f pitch=%.0f | acc=%.1f (x=%.1f y=%.1f z=%.1f)",
                 sys, gyr, acc, mag, h, rr, pp, am, ax, ay, az);
        break;
    }
    case 'G': {
        bool hd, hf;
        int sats;
        double la, lo;
        char last[96];
        if (s_gps_mutex) xSemaphoreTake(s_gps_mutex, portMAX_DELAY);
        hd = gps_has_data; hf = gps_has_fix; sats = gps_sats; la = gps_lat; lo = gps_lon;
        strncpy(last, gps_last_line, sizeof(last) - 1); last[sizeof(last) - 1] = 0;
        if (s_gps_mutex) xSemaphoreGive(s_gps_mutex);
        if (!hd) {
            snprintf(reply, reply_len, "GPS no data (check GPS TX->GPIO21)");
        } else if (!hf) {
            snprintf(reply, reply_len, "GPS data ok, NO FIX, sats=%d, last=%.60s", sats, last);
        } else {
            snprintf(reply, reply_len, "GPS FIX sats=%d lat=%.5f lon=%.5f", sats, la, lo);
        }
        break;
    }
    case '?':
        snprintf(reply, reply_len, "cmds: F[mm] B[mm] L[deg] R[deg] S E P[deg] T[deg] C D I N V G ?  (+remote: OTA<url> reboot bye)");
        break;
    default:
        snprintf(reply, reply_len, "ERR unknown cmd '%c' (? for help)", cmd);
        break;
    }
    if (s_motion_mutex) {
        xSemaphoreGive(s_motion_mutex);
    }
}

static void command_task(void *arg)
{
    int port = (int)arg;
    char line[128];
    int pos = 0;
    while (1) {
        uint8_t ch = 0;
        int n = uart_read_bytes(port, &ch, 1, pdMS_TO_TICKS(100));
        if (n <= 0) continue;
        if (ch == '\n' || ch == '\r') {
            if (pos > 0) {
                line[pos] = 0;
                char reply[128];
                char c = toupper((unsigned char)line[0]);
                if (c == 'E') {
                    s_explore_active = true;
                    snprintf(reply, sizeof(reply), "OK explore started");
                } else {
                    if (c == 'S') {
                        s_explore_active = false;
                        s_move_abort = true;
                    }
                    execute_command(line, reply, sizeof(reply));
                }
                char out[160];
                snprintf(out, sizeof(out), ">> %s\n", reply);
                if (port == UART_NUM_0) {
                    fputs(out, stdout);
                    fflush(stdout);
                } else {
                    uart_write_bytes(port, out, strlen(out));
                }
                pos = 0;
            }
        } else {
            if (pos < (int)sizeof(line) - 1) line[pos++] = (char)ch;
        }
    }
}

static void remote_debug_task(void *arg)
{
    remote_debug_init(execute_command);
    vTaskDelete(NULL);
}

void app_main(void)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running) {
        esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
        if (esp_ota_get_state_partition(running, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY) {
            esp_ota_mark_app_valid_cancel_rollback();
            ESP_LOGI(TAG, "OTA partition marked valid");
        }
    }

    xTaskCreate(remote_debug_task, "rdbg", 8192, NULL, 4, NULL);

    ESP_LOGI(TAG, "robot init: motors + servos + BNO055 + VL53L0X");

    dir_pins_init();
    pwm_init();
    car_stop();
    servo_pwm_init();

    ESP_LOGI(TAG, "LEDC freq = %u Hz, 10 bit, %d motors (idle)", (unsigned)LEDC_FREQ_HZ, MOTOR_COUNT);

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
    s_i2c_bus = bus_handle;

    if (i2c_scan(bus_handle) != ESP_OK) {
        ESP_LOGE(TAG, "I2C scan failed (bus stuck? check INA226/BNO055 wiring), continuing without I2C devices");
    }

    bool ina_ok = ina226_init(bus_handle, s_ina_addr);
    ESP_LOGI(TAG, "INA226 %s (scan addr=0x%02X)", ina_ok ? "OK" : "FAIL", s_ina_addr);

    i2c_master_dev_handle_t dev = NULL;
    uint8_t addr = BNO055_ADDR_PRIMARY;
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev));

    if (bno055_init(dev) != ESP_OK) {
        i2c_master_bus_rm_device(dev);
        addr = BNO055_ADDR_SECONDARY;
        dev_config.device_address = addr;
        ESP_LOGW(TAG, "retry at secondary addr 0x%02X", addr);
        ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &dev));
        ESP_ERROR_CHECK(bno055_init(dev));
    }
    ESP_LOGI(TAG, "BNO055 ready @ 0x%02X", addr);

    gpio_config_t xshut_cfg = {
        .pin_bit_mask = (1ULL << VL53L0X_REAR_XSHUT),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&xshut_cfg));
    gpio_set_level(VL53L0X_REAR_XSHUT, 0);
    vTaskDelay(pdMS_TO_TICKS(50));

    vl53l0x_t front = { .dev = NULL, .stop_variable = 0 };
    {
        i2c_master_dev_handle_t tmp = NULL;
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = VL53L0X_ADDR_DEFAULT,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg, &tmp));
        uint8_t id = 0, reg = 0xC0;
        i2c_master_transmit_receive(tmp, &reg, 1, &id, 1, pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
        if (id == 0xEE) {
            uint8_t buf[2] = { 0x8A, VL53L0X_ADDR_FRONT & 0x7F };
            i2c_master_transmit(tmp, buf, sizeof(buf), pdMS_TO_TICKS(I2C_MASTER_TIMEOUT_MS));
            vTaskDelay(pdMS_TO_TICKS(20));
            ESP_LOGI(TAG, "front readdressed 0x%02X -> 0x%02X", VL53L0X_ADDR_DEFAULT, VL53L0X_ADDR_FRONT);
        } else {
            ESP_LOGI(TAG, "front already at 0x%02X (id at 0x29=0x%02X)", VL53L0X_ADDR_FRONT, id);
        }
        i2c_master_bus_rm_device(tmp);
    }

    gpio_set_level(VL53L0X_REAR_XSHUT, 1);
    vTaskDelay(pdMS_TO_TICKS(50));

    bool front_ok = false;
    {
        i2c_master_dev_handle_t fdev = NULL;
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = VL53L0X_ADDR_FRONT,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg, &fdev));
        front.dev = fdev;
        front_ok = vl53l0x_init(&front);
        ESP_LOGI(TAG, "front @0x%02X %s", VL53L0X_ADDR_FRONT, front_ok ? "OK" : "FAIL");
    }

    vl53l0x_t rear = { .dev = NULL, .stop_variable = 0 };
    bool rear_ok = false;
    {
        i2c_master_dev_handle_t rdev = NULL;
        i2c_device_config_t cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = VL53L0X_ADDR_DEFAULT,
            .scl_speed_hz = I2C_MASTER_FREQ_HZ,
        };
        ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &cfg, &rdev));
        rear.dev = rdev;
        rear_ok = vl53l0x_init(&rear);
        ESP_LOGI(TAG, "rear @0x%02X %s", VL53L0X_ADDR_DEFAULT, rear_ok ? "OK" : "FAIL");
        if (!rear_ok) {
            ESP_LOGW(TAG, "rear init failed -- check XSHUT wire to GPIO38");
        }
    }

    s_bno_dev = dev;
    s_front = front;
    s_rear = rear;
    s_front_ok = front_ok;
    s_rear_ok = rear_ok;

    s_motion_mutex = xSemaphoreCreateMutex();

    uart_driver_install(UART_NUM_0, 512, 0, 0, NULL, 0);
    uart_vfs_dev_use_driver(UART_NUM_0);

    uart_config_t uart1_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(UART_NUM_1, &uart1_cfg);
    uart_set_pin(UART_NUM_1, CMD_UART1_TX, CMD_UART1_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM_1, 512, 512, 0, NULL, 0);

    s_gps_mutex = xSemaphoreCreateMutex();
    uart_config_t gps_cfg = {
        .baud_rate = GPS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_param_config(GPS_UART_NUM, &gps_cfg);
    uart_set_pin(GPS_UART_NUM, GPS_UART_TX, GPS_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(GPS_UART_NUM, 1024, 0, 0, NULL, 0);
    xTaskCreate(gps_task, "gps", 4096, NULL, 4, NULL);

    ESP_LOGI(TAG, "ready. cmds on UART0(USB) + UART1(GPIO4/3): F[mm] B[mm] L[ms] R[ms] S D ?");

    xTaskCreate(command_task, "cmd0", 4096, (void *)UART_NUM_0, 5, NULL);
    xTaskCreate(command_task, "cmd1", 4096, (void *)UART_NUM_1, 5, NULL);
#if !DIAG_MODE
    xTaskCreate(explore_task, "explore", 4096, NULL, 4, NULL);
    xTaskCreate(sensor_task, "sensor", 4096, NULL, 6, NULL);
#else
    ESP_LOGI(TAG, "*** DIAG_MODE: sensor/explore tasks stopped, I2C bus idle for voltage probe ***");
#endif

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
