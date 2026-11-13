#include "lps28dfw.h"

#define REG_CTRL_REG1   0x10    /* ODR[6:3] AVG[2:0] */
#define REG_CTRL_REG2   0x11    /* BOOT FS_MODE LFPF_CFG EN_LPFP BDU SWRESET - ONESHOT */
#define REG_CTRL_REG3   0x12    /* INT_H_L - PP_OD IF_ADD_INC */
#define REG_STATUS      0x27    /* .. T_DA P_DA */
#define REG_PRESS_XL    0x28

#define CTRL2_FS_MODE   (1u << 6)
#define CTRL2_BDU       (1u << 3)
#define CTRL2_ONESHOT   (1u << 0)
#define CTRL3_ADD_INC   (1u << 0)
#define STATUS_P_DA     (1u << 0)

static lps28_fs_t s_fs = LPS28_FS_4060;
static lps28_avg_t s_avg = LPS28_AVG_4;

static uint8_t ctrl2(void)
{
    return (uint8_t)((s_fs == LPS28_FS_4060 ? CTRL2_FS_MODE : 0) | CTRL2_BDU);
}

pbus_lanes_t lps28_config(pbus_lanes_t lanes, lps28_fs_t fs, lps28_avg_t avg)
{
    s_fs = fs;
    s_avg = avg;
    uint8_t v;
    v = CTRL3_ADD_INC;                                   /* auto-increment (default) */
    pbus_lanes_t ack = pbus_write_same(lanes, LPS28_ADDR, REG_CTRL_REG3, &v, 1);
    v = (uint8_t)((0u << 3) | (avg & 7));                /* ODR = 0000: one-shot / power-down */
    ack &= pbus_write_same(lanes, LPS28_ADDR, REG_CTRL_REG1, &v, 1);
    v = ctrl2();
    ack &= pbus_write_same(lanes, LPS28_ADDR, REG_CTRL_REG2, &v, 1);
    return ack;
}

pbus_lanes_t lps28_trigger(pbus_lanes_t lanes)
{
    uint8_t v = ctrl2() | CTRL2_ONESHOT;
    return pbus_write_same(lanes, LPS28_ADDR, REG_CTRL_REG2, &v, 1);
}

pbus_lanes_t lps28_read(pbus_lanes_t lanes, int32_t p[PBUS_NUM_LANES],
                        int16_t t[PBUS_NUM_LANES], pbus_lanes_t *ready)
{
    static pbus_buf_t b;    /* only called with the pbus mutex semantics of one caller at a time */
    pbus_lanes_t ack = pbus_read(lanes, LPS28_ADDR, REG_STATUS, &b, 6);
    pbus_lanes_t rdy = 0;
    for (int l = 0; l < PBUS_NUM_LANES; l++) {
        if (!(ack & (1u << l))) {
            continue;
        }
        const uint8_t *r = b.b[l];
        if (r[0] & STATUS_P_DA) {
            rdy |= 1u << l;
        }
        int32_t raw = (int32_t)((uint32_t)r[3] << 24 | (uint32_t)r[2] << 16 | (uint32_t)r[1] << 8) >> 8;
        p[l] = raw;
        if (t) {
            t[l] = (int16_t)((uint16_t)r[5] << 8 | r[4]);
        }
    }
    if (ready) {
        *ready = rdy;
    }
    return ack;
}

lps28_fs_t lps28_get_fs(void) { return s_fs; }

lps28_avg_t lps28_get_avg(void) { return s_avg; }

int lps28_avg_samples(lps28_avg_t a)
{
    static const int n[8] = {4, 8, 16, 32, 64, 128, 0, 512};
    return n[a & 7];
}

float lps28_lsb_per_hpa(void) { return s_fs == LPS28_FS_4060 ? 2048.0f : 4096.0f; }
