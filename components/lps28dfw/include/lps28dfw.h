/*
 * LPS28DFW pressure sensor, lane-parallel over pbus.
 *
 * Sampling is one-shot: a single broadcast write triggers all lanes at the
 * same instant, so the 3x3 matrix is time-aligned (no drift between the
 * 9 free-running oscillators).
 */
#pragma once
#include <stdint.h>
#include "pbus.h"

#define LPS28_ADDR          0x5C    /* SA0 = 0 on all sensors */
#define LPS28_WHO_AM_I_VAL  0xB4

typedef enum { LPS28_FS_1260 = 0, LPS28_FS_4060 = 1 } lps28_fs_t;

/* AVG field: 0=4, 1=8, 2=16, 3=32, 4=64, 5=128, 7=512 samples */
typedef enum {
    LPS28_AVG_4 = 0, LPS28_AVG_8, LPS28_AVG_16, LPS28_AVG_32,
    LPS28_AVG_64, LPS28_AVG_128, LPS28_AVG_512 = 7,
} lps28_avg_t;

/* Configure for one-shot mode. Returns lanes that ACKed. */
pbus_lanes_t lps28_config(pbus_lanes_t lanes, lps28_fs_t fs, lps28_avg_t avg);

/* Start a conversion on all lanes simultaneously. */
pbus_lanes_t lps28_trigger(pbus_lanes_t lanes);

/* Read the last conversion. p: raw 24-bit signed, t: 0.01 degC.
 * *ready: lanes whose STATUS.P_DA was set (fresh data). Returns ACK lanes. */
pbus_lanes_t lps28_read(pbus_lanes_t lanes, int32_t p[PBUS_NUM_LANES],
                        int16_t t[PBUS_NUM_LANES], pbus_lanes_t *ready);

lps28_fs_t  lps28_get_fs(void);
lps28_avg_t lps28_get_avg(void);
int         lps28_avg_samples(lps28_avg_t a);
float       lps28_lsb_per_hpa(void);        /* 4096 (1260 hPa) or 2048 (4060 hPa) */
