#include "tmag5273.h"

#define REG_DEVICE_CONFIG_1     0x00    /* CRC_EN MAG_TEMPCO[6:5] CONV_AVG[4:2] I2C_RD[1:0] */
#define REG_DEVICE_CONFIG_2     0x01    /* THR_HYST[7:5] LP_LN GLITCH_FILTER TRIGGER_MODE OP_MODE[1:0] */
#define REG_SENSOR_CONFIG_1     0x02    /* MAG_CH_EN[7:4] SLEEPTIME[3:0] */
#define REG_SENSOR_CONFIG_2     0x03    /* - THRX_COUNT MAG_THR_DIR MAG_GAIN_CH ANGLE_EN[3:2] X_Y_RANGE Z_RANGE */
#define REG_X_MSB               0x12    /* X, Y, Z (MSB first), CONV_STATUS, ANGLE MSB/LSB */

#define MAG_CH_XYZ              0x7
#define DC2_LOW_NOISE           (1u << 4)
#define OP_STANDBY              0x0     /* trigger mode: one conversion per trigger */
#define REG_TRIGGER             0x80    /* register-address MSB = conversion trigger */

static pbus_lanes_t wr(pbus_lanes_t lanes, uint8_t reg, uint8_t v)
{
    return pbus_write_same(lanes, TMAG_ADDR, reg, &v, 1);
}

pbus_lanes_t tmag_config(pbus_lanes_t lanes, tmag_plane_t plane, uint8_t conv_avg)
{
    pbus_lanes_t ack = lanes;
    ack &= wr(lanes, REG_DEVICE_CONFIG_2, 0x00);                         /* stand-by while configuring */
    ack &= wr(lanes, REG_DEVICE_CONFIG_1, (uint8_t)((conv_avg & 7) << 2)); /* std 3-byte I2C read */
    ack &= wr(lanes, REG_SENSOR_CONFIG_1, (uint8_t)(MAG_CH_XYZ << 4));
    ack &= wr(lanes, REG_SENSOR_CONFIG_2, (uint8_t)((plane & 3) << 2));  /* +-133 mT ranges */
    ack &= wr(lanes, REG_DEVICE_CONFIG_2, DC2_LOW_NOISE | OP_STANDBY);
    return ack;
}

pbus_lanes_t tmag_trigger(pbus_lanes_t lanes)
{
    /* Standard write with the trigger bit set (datasheet 6.5.1.3.1), rewriting
     * DEVICE_CONFIG_2 with its current value. */
    return wr(lanes, REG_TRIGGER | REG_DEVICE_CONFIG_2, DC2_LOW_NOISE | OP_STANDBY);
}

uint32_t tmag_conv_us(uint8_t conv_avg)
{
    /* Datasheet table 6-4, three axes: 10.0 / 5.7 / 3.1 / 1.6 / 0.8 / 0.4 kSPS,
     * + 70 us standby -> measure, + ~15 % margin (oscillator, CORDIC). */
    static const uint16_t us[6] = {100, 175, 323, 625, 1250, 2500};
    uint32_t t = us[conv_avg > 5 ? 5 : conv_avg] + 70;
    return t + t / 7;
}

pbus_lanes_t tmag_read(pbus_lanes_t lanes, int16_t xyz[PBUS_NUM_LANES][3], uint16_t ang[PBUS_NUM_LANES])
{
    static pbus_buf_t b;
    pbus_lanes_t ack = pbus_read(lanes, TMAG_ADDR, REG_X_MSB, &b, 9);
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (!(ack & (1u << l))) {
            continue;
        }
        const uint8_t *r = b.b[l];
        for (int a = 0; a < 3; a++) {
            xyz[l][a] = (int16_t)((uint16_t)r[2 * a] << 8 | r[2 * a + 1]);
        }
        ang[l] = (uint16_t)(((uint16_t)r[7] << 8 | r[8]) & 0x1FFF);
    }
    return ack;
}

const char *tmag_plane_name(tmag_plane_t p)
{
    static const char *n[] = {"off", "xy", "yz", "xz"};
    return n[p & 3];
}
