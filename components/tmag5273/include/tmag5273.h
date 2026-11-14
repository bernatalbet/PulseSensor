/*
 * TMAG5273A2 3D Hall sensor, lane-parallel over pbus.
 * Triggered (standby) mode, XYZ + on-chip CORDIC angle: the sensor converts
 * only after tmag_trigger() and goes back to standby (~5 uA instead of 3 mA
 * in continuous mode). One read returns X, Y, Z, CONV_STATUS and ANGLE for
 * every lane at once.
 */
#pragma once
#include <stdint.h>
#include "pbus.h"

#define TMAG_ADDR           0x35
#define TMAG_FULL_SCALE_MT  133.0f  /* A2, X_Y_RANGE = Z_RANGE = 0 */
#define TMAG_ANGLE_LSB_DEG  16      /* angle register: 1/16 degree */

typedef enum { TMAG_ANGLE_OFF = 0, TMAG_ANGLE_XY = 1, TMAG_ANGLE_YZ = 2, TMAG_ANGLE_XZ = 3 } tmag_plane_t;

/* CONV_AVG: 0=1x 1=2x 2=4x 3=8x 4=16x 5=32x */
pbus_lanes_t tmag_config(pbus_lanes_t lanes, tmag_plane_t plane, uint8_t conv_avg);

/* Start one conversion on every lane (one short broadcast write). */
pbus_lanes_t tmag_trigger(pbus_lanes_t lanes);

/* Time from trigger to data ready for XYZ with the given CONV_AVG. */
uint32_t tmag_conv_us(uint8_t conv_avg);

/* xyz: raw signed 16-bit (full scale = +-TMAG_FULL_SCALE_MT),
 * ang: 1/16 deg (0..5759). Returns ACK lanes. */
pbus_lanes_t tmag_read(pbus_lanes_t lanes, int16_t xyz[PBUS_NUM_LANES][3], uint16_t ang[PBUS_NUM_LANES]);

const char *tmag_plane_name(tmag_plane_t p);
