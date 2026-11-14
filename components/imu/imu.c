#include "imu.h"
#include "board_pins.h"

#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "imu";

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static uint8_t s_addr;

esp_err_t imu_init(void)
{
    i2c_master_bus_config_t bc = {
        .i2c_port = 0,
        .sda_io_num = PIN_IMU_SDA,
        .scl_io_num = PIN_IMU_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,   /* external pull-ups on always-on rail */
    };
    esp_err_t err = i2c_new_master_bus(&bc, &s_bus);
    if (err != ESP_OK) {
        return err;
    }

    const uint8_t cand[] = {IMU_ADDR_SA0_LOW, IMU_ADDR_SA0_HIGH};
    for (size_t i = 0; i < sizeof(cand); i++) {
        if (i2c_master_probe(s_bus, cand[i], 20) == ESP_OK) {
            s_addr = cand[i];
            break;
        }
    }
    if (!s_addr) {
        ESP_LOGW(TAG, "LSM6DSO not found at 0x6A/0x6B");
        return ESP_ERR_NOT_FOUND;
    }

    i2c_device_config_t dc = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = s_addr,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(s_bus, &dc, &s_dev);
    if (err != ESP_OK) {
        s_addr = 0;
        return err;
    }
    uint8_t who = 0;
    imu_read(IMU_REG_WHO_AM_I, &who, 1);
    ESP_LOGI(TAG, "found at 0x%02X, WHO_AM_I=0x%02X%s", s_addr, who,
             who == IMU_WHO_AM_I_VAL ? "" : " (unexpected)");
    return ESP_OK;
}

uint8_t imu_addr(void) { return s_addr; }

esp_err_t imu_read(uint8_t reg, uint8_t *buf, size_t len)
{
    if (!s_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, len, 20);
}

esp_err_t imu_write(uint8_t reg, uint8_t val)
{
    if (!s_dev) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t b[2] = {reg, val};
    return i2c_master_transmit(s_dev, b, 2, 20);
}

#define REG_CTRL1_XL    0x10
#define REG_CTRL2_G     0x11
#define REG_CTRL3_C     0x12
#define REG_OUTX_L_G    0x22    /* gyro X,Y,Z then accel X,Y,Z, little endian */

esp_err_t imu_config_stream(void)
{
    imu_write(0x5E, 0x00);                              /* MD1_CFG: no flip interrupt while awake */
    imu_write(0x15, 0x00);                              /* CTRL6_C: high-performance accel */
    esp_err_t err = imu_write(REG_CTRL3_C, 0x44);       /* BDU | IF_INC */
    if (err == ESP_OK) {
        err = imu_write(REG_CTRL1_XL, 0x58);            /* 208 Hz, +-4 g */
    }
    if (err == ESP_OK) {
        err = imu_write(REG_CTRL2_G, 0x54);             /* 208 Hz, 500 dps */
    }
    return err;
}

esp_err_t imu_power_down(void)
{
    esp_err_t err = imu_write(REG_CTRL2_G, 0x00);
    if (err == ESP_OK) {
        err = imu_write(REG_CTRL1_XL, 0x00);
    }
    return err;
}

esp_err_t imu_read_raw(int16_t raw[6])
{
    uint8_t b[12];
    esp_err_t err = imu_read(REG_OUTX_L_G, b, sizeof(b));
    if (err != ESP_OK) {
        return err;
    }
    for (int i = 0; i < 3; i++) {
        raw[3 + i] = (int16_t)((uint16_t)b[2 * i + 1] << 8 | b[2 * i]);       /* gyro */
        raw[i] = (int16_t)((uint16_t)b[6 + 2 * i + 1] << 8 | b[6 + 2 * i]);   /* accel */
    }
    return ESP_OK;
}

#define REG_CTRL6_C     0x15
#define REG_CTRL8_XL    0x17
#define REG_D6D_SRC     0x1D
#define REG_TAP_CFG0    0x56
#define REG_TAP_CFG2    0x58
#define REG_TAP_THS_6D  0x59
#define REG_MD1_CFG     0x5E

esp_err_t imu_config_flip_wake(void)
{
    const uint8_t seq[][2] = {
        {REG_CTRL2_G, 0x00},        /* gyro off */
        {REG_CTRL1_XL, 0x20},       /* accel 26 Hz, +-2 g */
        {REG_CTRL6_C, 0x10},        /* XL_HM_MODE = 1: low-power accel */
        {REG_CTRL8_XL, 0x01},       /* LOW_PASS_ON_6D */
        {REG_TAP_THS_6D, 0x40},     /* 6D threshold 60 deg */
        {REG_TAP_CFG0, 0x01},       /* LIR: latched interrupts */
        {REG_TAP_CFG2, 0x80},       /* INTERRUPTS_ENABLE */
        {REG_MD1_CFG, 0x04},        /* INT1_6D */
    };
    for (size_t i = 0; i < sizeof(seq) / sizeof(seq[0]); i++) {
        esp_err_t err = imu_write(seq[i][0], seq[i][1]);
        if (err != ESP_OK) {
            return err;
        }
    }
    uint8_t src;
    return imu_read_d6d(&src);      /* clear a pending latch */
}

esp_err_t imu_read_d6d(uint8_t *src)
{
    return imu_read(REG_D6D_SRC, src, 1);
}
