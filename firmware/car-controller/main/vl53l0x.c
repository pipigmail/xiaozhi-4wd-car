#include "vl53l0x.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "vl53l0x";

#define I2C_TIMEOUT_MS  1000
#define VLX_TO_US       500000

enum {
    REG_SYSRANGE_START = 0x00,
    REG_SYSTEM_SEQUENCE_CONFIG = 0x01,
    REG_SYSTEM_INTERRUPT_CONFIG_GPIO = 0x0A,
    REG_SYSTEM_INTERRUPT_CLEAR = 0x0B,
    REG_GPIO_HV_MUX_ACTIVE_HIGH = 0x84,
    REG_RESULT_INTERRUPT_STATUS = 0x13,
    REG_RESULT_RANGE_STATUS = 0x14,
    REG_MSRC_CONFIG_CONTROL = 0x60,
    REG_MSRC_CONFIG_TIMEOUT_MACROP = 0x46,
    REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = 0x44,
    REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD = 0x70,
    REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x71,
    REG_PRE_RANGE_CONFIG_VCSEL_PERIOD = 0x50,
    REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI = 0x51,
    REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0 = 0xB0,
    REG_GLOBAL_CONFIG_REF_EN_START_SELECT = 0xB6,
    REG_DYNAMIC_SPAD_REF_EN_START_OFFSET = 0x4F,
    REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD = 0x4E,
    REG_IDENTIFICATION_MODEL_ID = 0xC0,
    REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV = 0x89,
    REG_I2C_SLAVE_DEVICE_ADDRESS = 0x8A,
};

static uint32_t vlx_timing_budget_us;
static int64_t vlx_to_start;

static inline void vlx_to_reset(void) { vlx_to_start = esp_timer_get_time(); }
static inline bool vlx_to_expired(void) { return (esp_timer_get_time() - vlx_to_start) > VLX_TO_US; }

#define decodeVcselPeriod(rv)    (((rv) + 1) << 1)
#define calcMacroPeriod(vcsel_p) ((((uint32_t)2304 * (vcsel_p) * 1655) + 500) / 1000)

static esp_err_t wr8(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(dev, b, sizeof(b), pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t wr16(i2c_master_dev_handle_t dev, uint8_t reg, uint16_t val)
{
    uint8_t b[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF) };
    return i2c_master_transmit(dev, b, sizeof(b), pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static uint8_t rd8(i2c_master_dev_handle_t dev, uint8_t reg)
{
    uint8_t v = 0;
    i2c_master_transmit_receive(dev, &reg, 1, &v, 1, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    return v;
}

static uint16_t rd16(i2c_master_dev_handle_t dev, uint8_t reg)
{
    uint8_t d[2] = { 0 };
    i2c_master_transmit_receive(dev, &reg, 1, d, sizeof(d), pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    return ((uint16_t)d[0] << 8) | d[1];
}

static void rd_multi(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *dst, uint8_t n)
{
    i2c_master_transmit_receive(dev, &reg, 1, dst, n, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static void wr_multi(i2c_master_dev_handle_t dev, uint8_t reg, const uint8_t *src, uint8_t n)
{
    uint8_t b[16] = { 0 };
    b[0] = reg;
    for (uint8_t i = 0; i < n && (i + 1) < sizeof(b); i++) {
        b[1 + i] = src[i];
    }
    i2c_master_transmit(dev, b, 1 + n, pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static uint8_t vcsel_period(i2c_master_dev_handle_t dev, uint8_t reg)
{
    return decodeVcselPeriod(rd8(dev, reg));
}

static uint16_t decode_timeout(uint16_t reg_val)
{
    return (uint16_t)((reg_val & 0x00FF) << (uint16_t)((reg_val & 0xFF00) >> 8)) + 1;
}

static uint16_t encode_timeout(uint32_t timeout_mclks)
{
    uint32_t ls_byte = 0;
    uint16_t ms_byte = 0;
    if (timeout_mclks > 0) {
        ls_byte = timeout_mclks - 1;
        while ((ls_byte & 0xFFFFFF00) > 0) {
            ls_byte >>= 1;
            ms_byte++;
        }
        return (ms_byte << 8) | (ls_byte & 0xFF);
    }
    return 0;
}

static uint32_t mclks_to_us(uint16_t mclks, uint8_t vcsel_p)
{
    uint32_t macro_ns = calcMacroPeriod(vcsel_p);
    return ((mclks * macro_ns) + 500) / 1000;
}

static uint32_t us_to_mclks(uint32_t us, uint8_t vcsel_p)
{
    uint32_t macro_ns = calcMacroPeriod(vcsel_p);
    return (((us * 1000) + (macro_ns / 2)) / macro_ns);
}

typedef struct {
    bool tcc, dss, msrc, pre_range, final_range;
} seq_enables_t;

typedef struct {
    uint16_t pre_range_vcsel_p, final_range_vcsel_p;
    uint16_t msrc_dss_tcc_mclks, pre_range_mclks, final_range_mclks;
    uint32_t msrc_dss_tcc_us, pre_range_us, final_range_us;
} seq_timeouts_t;

static void get_seq_enables(i2c_master_dev_handle_t dev, seq_enables_t *e)
{
    uint8_t sc = rd8(dev, REG_SYSTEM_SEQUENCE_CONFIG);
    e->tcc = (sc >> 4) & 0x1;
    e->dss = (sc >> 3) & 0x1;
    e->msrc = (sc >> 2) & 0x1;
    e->pre_range = (sc >> 6) & 0x1;
    e->final_range = (sc >> 7) & 0x1;
}

static void get_seq_timeouts(i2c_master_dev_handle_t dev, const seq_enables_t *e, seq_timeouts_t *t)
{
    t->pre_range_vcsel_p = vcsel_period(dev, REG_PRE_RANGE_CONFIG_VCSEL_PERIOD);
    t->msrc_dss_tcc_mclks = rd8(dev, REG_MSRC_CONFIG_TIMEOUT_MACROP) + 1;
    t->msrc_dss_tcc_us = mclks_to_us(t->msrc_dss_tcc_mclks, t->pre_range_vcsel_p);
    t->pre_range_mclks = decode_timeout(rd16(dev, REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    t->pre_range_us = mclks_to_us(t->pre_range_mclks, t->pre_range_vcsel_p);
    t->final_range_vcsel_p = vcsel_period(dev, REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD);
    t->final_range_mclks = decode_timeout(rd16(dev, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI));
    if (e->pre_range) {
        t->final_range_mclks -= t->pre_range_mclks;
    }
    t->final_range_us = mclks_to_us(t->final_range_mclks, t->final_range_vcsel_p);
}

static uint32_t get_measurement_timing_budget(i2c_master_dev_handle_t dev)
{
    const uint16_t StartOverhead = 1910, EndOverhead = 960, MsrcOverhead = 660;
    const uint16_t TccOverhead = 590, DssOverhead = 690, PreRangeOverhead = 660, FinalRangeOverhead = 550;
    seq_enables_t e;
    seq_timeouts_t t;
    uint32_t budget = StartOverhead + EndOverhead;
    get_seq_enables(dev, &e);
    get_seq_timeouts(dev, &e, &t);
    if (e.tcc) budget += t.msrc_dss_tcc_us + TccOverhead;
    if (e.dss) budget += 2 * (t.msrc_dss_tcc_us + DssOverhead);
    else if (e.msrc) budget += t.msrc_dss_tcc_us + MsrcOverhead;
    if (e.pre_range) budget += t.pre_range_us + PreRangeOverhead;
    if (e.final_range) budget += t.final_range_us + FinalRangeOverhead;
    vlx_timing_budget_us = budget;
    return budget;
}

static bool set_measurement_timing_budget(i2c_master_dev_handle_t dev, uint32_t budget_us)
{
    const uint16_t StartOverhead = 1910, EndOverhead = 960, MsrcOverhead = 660;
    const uint16_t TccOverhead = 590, DssOverhead = 690, PreRangeOverhead = 660, FinalRangeOverhead = 550;
    seq_enables_t e;
    seq_timeouts_t t;
    uint32_t used = StartOverhead + EndOverhead;
    get_seq_enables(dev, &e);
    get_seq_timeouts(dev, &e, &t);
    if (e.tcc) used += t.msrc_dss_tcc_us + TccOverhead;
    if (e.dss) used += 2 * (t.msrc_dss_tcc_us + DssOverhead);
    else if (e.msrc) used += t.msrc_dss_tcc_us + MsrcOverhead;
    if (e.pre_range) used += t.pre_range_us + PreRangeOverhead;
    if (e.final_range) {
        used += FinalRangeOverhead;
        if (used > budget_us) return false;
        uint32_t final_us = budget_us - used;
        uint32_t final_mclks = us_to_mclks(final_us, t.final_range_vcsel_p);
        if (e.pre_range) final_mclks += t.pre_range_mclks;
        wr16(dev, REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encode_timeout(final_mclks));
        vlx_timing_budget_us = budget_us;
    }
    return true;
}

static bool set_signal_rate_limit(i2c_master_dev_handle_t dev, float limit)
{
    if (limit < 0 || limit > 511.99f) return false;
    wr16(dev, REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(limit * (1 << 7)));
    return true;
}

static bool get_spad_info(i2c_master_dev_handle_t dev, uint8_t *count, bool *is_aperture)
{
    uint8_t tmp;
    wr8(dev, 0x80, 0x01);
    wr8(dev, 0xFF, 0x01);
    wr8(dev, 0x00, 0x00);
    wr8(dev, 0xFF, 0x06);
    wr8(dev, 0x83, rd8(dev, 0x83) | 0x04);
    wr8(dev, 0xFF, 0x07);
    wr8(dev, 0x81, 0x01);
    wr8(dev, 0x80, 0x01);
    wr8(dev, 0x94, 0x6b);
    wr8(dev, 0x83, 0x00);
    vlx_to_reset();
    while (rd8(dev, 0x83) == 0x00) {
        if (vlx_to_expired()) return false;
    }
    wr8(dev, 0x83, 0x01);
    tmp = rd8(dev, 0x92);
    *count = tmp & 0x7f;
    *is_aperture = (tmp >> 7) & 0x01;
    wr8(dev, 0x81, 0x00);
    wr8(dev, 0xFF, 0x06);
    wr8(dev, 0x83, rd8(dev, 0x83) & ~0x04);
    wr8(dev, 0xFF, 0x01);
    wr8(dev, 0x00, 0x01);
    wr8(dev, 0xFF, 0x00);
    wr8(dev, 0x80, 0x00);
    return true;
}

static bool perform_single_ref_calibration(i2c_master_dev_handle_t dev, uint8_t vhv_init_byte)
{
    wr8(dev, REG_SYSRANGE_START, 0x01 | vhv_init_byte);
    vlx_to_reset();
    while ((rd8(dev, REG_RESULT_INTERRUPT_STATUS) & 0x07) == 0) {
        if (vlx_to_expired()) return false;
    }
    wr8(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    wr8(dev, REG_SYSRANGE_START, 0x00);
    return true;
}

bool vl53l0x_init(vl53l0x_t *s)
{
    i2c_master_dev_handle_t dev = s->dev;
    if (rd8(dev, REG_IDENTIFICATION_MODEL_ID) != 0xEE) {
        ESP_LOGE(TAG, "model id != 0xEE");
        return false;
    }

    wr8(dev, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, rd8(dev, REG_VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV) | 0x01);
    wr8(dev, 0x88, 0x00);
    wr8(dev, 0x80, 0x01);
    wr8(dev, 0xFF, 0x01);
    wr8(dev, 0x00, 0x00);
    s->stop_variable = rd8(dev, 0x91);
    wr8(dev, 0x00, 0x01);
    wr8(dev, 0xFF, 0x00);
    wr8(dev, 0x80, 0x00);
    wr8(dev, REG_MSRC_CONFIG_CONTROL, rd8(dev, REG_MSRC_CONFIG_CONTROL) | 0x12);
    set_signal_rate_limit(dev, 0.25f);
    wr8(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0xFF);

    uint8_t spad_count = 0;
    bool is_aperture = false;
    if (!get_spad_info(dev, &spad_count, &is_aperture)) {
        ESP_LOGE(TAG, "get_spad_info failed");
        return false;
    }
    uint8_t ref_spad_map[6];
    rd_multi(dev, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);
    wr8(dev, 0xFF, 0x01);
    wr8(dev, REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
    wr8(dev, REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
    wr8(dev, 0xFF, 0x00);
    wr8(dev, REG_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);
    uint8_t first = is_aperture ? 12 : 0;
    uint8_t enabled = 0;
    for (uint8_t i = 0; i < 48; i++) {
        if (i < first || enabled == spad_count) {
            ref_spad_map[i / 8] &= ~(1 << (i % 8));
        } else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x1) {
            enabled++;
        }
    }
    wr_multi(dev, REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

    wr8(dev, 0xFF, 0x01); wr8(dev, 0x00, 0x00);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x09, 0x00); wr8(dev, 0x10, 0x00); wr8(dev, 0x11, 0x00);
    wr8(dev, 0x24, 0x01); wr8(dev, 0x25, 0xFF); wr8(dev, 0x75, 0x00);
    wr8(dev, 0xFF, 0x01); wr8(dev, 0x4E, 0x2C); wr8(dev, 0x48, 0x00); wr8(dev, 0x30, 0x20);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x30, 0x09); wr8(dev, 0x54, 0x00); wr8(dev, 0x31, 0x04);
    wr8(dev, 0x32, 0x03); wr8(dev, 0x40, 0x83); wr8(dev, 0x46, 0x25); wr8(dev, 0x60, 0x00);
    wr8(dev, 0x27, 0x00); wr8(dev, 0x50, 0x06); wr8(dev, 0x51, 0x00); wr8(dev, 0x52, 0x96);
    wr8(dev, 0x56, 0x08); wr8(dev, 0x57, 0x30); wr8(dev, 0x61, 0x00); wr8(dev, 0x62, 0x00);
    wr8(dev, 0x64, 0x00); wr8(dev, 0x65, 0x00); wr8(dev, 0x66, 0xA0);
    wr8(dev, 0xFF, 0x01); wr8(dev, 0x22, 0x32); wr8(dev, 0x47, 0x14); wr8(dev, 0x49, 0xFF); wr8(dev, 0x4A, 0x00);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x7A, 0x0A); wr8(dev, 0x7B, 0x00); wr8(dev, 0x78, 0x21);
    wr8(dev, 0xFF, 0x01); wr8(dev, 0x23, 0x34); wr8(dev, 0x42, 0x00); wr8(dev, 0x44, 0xFF);
    wr8(dev, 0x45, 0x26); wr8(dev, 0x46, 0x05); wr8(dev, 0x40, 0x40); wr8(dev, 0x0E, 0x06);
    wr8(dev, 0x20, 0x1A); wr8(dev, 0x43, 0x40);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x34, 0x03); wr8(dev, 0x35, 0x44);
    wr8(dev, 0xFF, 0x01); wr8(dev, 0x31, 0x04); wr8(dev, 0x4B, 0x09); wr8(dev, 0x4C, 0x05); wr8(dev, 0x4D, 0x04);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x44, 0x00); wr8(dev, 0x45, 0x20); wr8(dev, 0x47, 0x08);
    wr8(dev, 0x48, 0x28); wr8(dev, 0x67, 0x00); wr8(dev, 0x70, 0x04); wr8(dev, 0x71, 0x01);
    wr8(dev, 0x72, 0xFE); wr8(dev, 0x76, 0x00); wr8(dev, 0x77, 0x00);
    wr8(dev, 0xFF, 0x01); wr8(dev, 0x0D, 0x01);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x80, 0x01); wr8(dev, 0x01, 0xF8);
    wr8(dev, 0xFF, 0x01); wr8(dev, 0x8E, 0x01); wr8(dev, 0x00, 0x01);
    wr8(dev, 0xFF, 0x00); wr8(dev, 0x80, 0x00);

    wr8(dev, REG_SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04);
    wr8(dev, REG_GPIO_HV_MUX_ACTIVE_HIGH, rd8(dev, REG_GPIO_HV_MUX_ACTIVE_HIGH) & ~0x10);
    wr8(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);

    vlx_timing_budget_us = get_measurement_timing_budget(dev);
    wr8(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);
    set_measurement_timing_budget(dev, vlx_timing_budget_us);

    wr8(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0x01);
    if (!perform_single_ref_calibration(dev, 0x40)) {
        ESP_LOGE(TAG, "vhv calibration failed");
        return false;
    }
    wr8(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0x02);
    if (!perform_single_ref_calibration(dev, 0x00)) {
        ESP_LOGE(TAG, "phase calibration failed");
        return false;
    }
    wr8(dev, REG_SYSTEM_SEQUENCE_CONFIG, 0xE8);

    ESP_LOGI(TAG, "init OK (stop_var=0x%02X budget=%luus spads=%u aperture=%d)",
             s->stop_variable, (unsigned long)vlx_timing_budget_us, spad_count, is_aperture);
    return true;
}

esp_err_t vl53l0x_set_address(vl53l0x_t *s, uint8_t new_addr)
{
    return wr8(s->dev, REG_I2C_SLAVE_DEVICE_ADDRESS, new_addr & 0x7F);
}

uint16_t vl53l0x_read_range_single_mm(vl53l0x_t *s)
{
    i2c_master_dev_handle_t dev = s->dev;
    wr8(dev, 0x80, 0x01);
    wr8(dev, 0xFF, 0x01);
    wr8(dev, 0x00, 0x00);
    wr8(dev, 0x91, s->stop_variable);
    wr8(dev, 0x00, 0x01);
    wr8(dev, 0xFF, 0x00);
    wr8(dev, 0x80, 0x00);

    wr8(dev, REG_SYSRANGE_START, 0x01);
    vlx_to_reset();
    while (rd8(dev, REG_SYSRANGE_START) & 0x01) {
        if (vlx_to_expired()) return 65535;
    }

    vlx_to_reset();
    while ((rd8(dev, REG_RESULT_INTERRUPT_STATUS) & 0x07) == 0) {
        if (vlx_to_expired()) return 65535;
    }

    uint16_t range = rd16(dev, REG_RESULT_RANGE_STATUS + 10);
    wr8(dev, REG_SYSTEM_INTERRUPT_CLEAR, 0x01);
    return range;
}
