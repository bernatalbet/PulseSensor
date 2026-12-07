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
        ESP_LOGW(TAG, "LSM6DSV not found at 0x6A/0x6B");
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

/* LSM6DSV registers (main page). */
#define REG_CTRL1           0x10    /* OP_MODE_XL[6:4] | ODR_XL[3:0] */
#define REG_CTRL2           0x11    /* OP_MODE_G[6:4]  | ODR_G[3:0]  */
#define REG_CTRL3           0x12    /* BDU bit 6, IF_INC bit 2 */
#define REG_CTRL6           0x15    /* LPF1_G_BW[6:4] | FS_G[3:0] */
#define REG_CTRL8           0x17    /* HP_LPF2_XL_BW[7:5] | FS_XL[1:0] */
#define REG_OUTX_L_G        0x22    /* gyro X,Y,Z then accel X,Y,Z, little endian */
#define REG_D6D_SRC         0x47
#define REG_FUNCTIONS_EN    0x50    /* INTERRUPTS_ENABLE bit 7 */
#define REG_TAP_CFG0        0x56    /* LOW_PASS_ON_6D bit 6, LIR bit 0 */
#define REG_TAP_THS_6D      0x59    /* SIXD_THS[6:5] */
#define REG_MD1_CFG         0x5E    /* INT1_6D bit 2 */

/* CTRL1/CTRL2 operating modes and ODR codes */
#define OPM_HP              (0u << 4)   /* high performance */
#define OPM_XL_LP1          (4u << 4)   /* accel low-power mode 1 (2 averages) */
#define ODR_OFF             0x0
#define ODR_30HZ            0x4
#define ODR_240HZ           0x7

#define FS_G_500DPS         0x2
#define FS_XL_2G            0x0
#define FS_XL_4G            0x1

static esp_err_t write_seq(const uint8_t (*seq)[2], size_t n)
{
    for (size_t i = 0; i < n; i++) {
        esp_err_t err = imu_write(seq[i][0], seq[i][1]);
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

esp_err_t imu_config_stream(void)
{
    const uint8_t seq[][2] = {
        {REG_MD1_CFG, 0x00},                    /* no flip interrupt while awake */
        {REG_FUNCTIONS_EN, 0x00},
        {REG_TAP_CFG0, 0x00},
        {REG_CTRL3, 0x44},                      /* BDU | IF_INC */
        {REG_CTRL8, FS_XL_4G},                  /* +-4 g */
        {REG_CTRL6, FS_G_500DPS},               /* 500 dps */
        {REG_CTRL1, OPM_HP | ODR_240HZ},
        {REG_CTRL2, OPM_HP | ODR_240HZ},
    };
    return write_seq(seq, sizeof(seq) / sizeof(seq[0]));
}

esp_err_t imu_power_down(void)
{
    esp_err_t err = imu_write(REG_CTRL2, ODR_OFF);
    if (err == ESP_OK) {
        err = imu_write(REG_CTRL1, ODR_OFF);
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

esp_err_t imu_config_flip_wake(void)
{
    const uint8_t seq[][2] = {
        {REG_CTRL2, ODR_OFF},                   /* gyro off */
        {REG_CTRL8, FS_XL_2G},
        {REG_CTRL1, OPM_XL_LP1 | ODR_30HZ},     /* accel 30 Hz low-power */
        {REG_TAP_THS_6D, 0x40},                 /* 6D threshold 60 deg */
        {REG_TAP_CFG0, 0x41},                   /* LOW_PASS_ON_6D | LIR (latched) */
        {REG_FUNCTIONS_EN, 0x80},               /* INTERRUPTS_ENABLE */
        {REG_MD1_CFG, 0x04},                    /* INT1_6D (INT1 active high, push-pull: defaults) */
    };
    esp_err_t err = write_seq(seq, sizeof(seq) / sizeof(seq[0]));
    if (err != ESP_OK) {
        return err;
    }
    uint8_t src;
    return imu_read_d6d(&src);      /* clear a pending latch */
}

esp_err_t imu_read_d6d(uint8_t *src)
{
    return imu_read(REG_D6D_SRC, src, 1);
}
