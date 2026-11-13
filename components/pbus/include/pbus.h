/*
 * pbus: parallel bit-banged I2C master.
 *
 * One shared SCL and PBUS_NUM_LANES independent SDA lines. Every transaction
 * runs on a set of lanes simultaneously: the address/register bytes are
 * common, data bytes can differ per lane, and the result reports which lanes
 * ACKed. All pins are in GPIO bank 1, so one register access drives or samples
 * all lanes at the same instant.
 *
 * Lane index: 0..8 = A1,A2,A3,B1,B2,B3,C1,C2,C3.
 */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"
#include "board_pins.h"

typedef uint16_t pbus_lanes_t;              /* bit i = lane i */

#define PBUS_LANE(branch, idx)  ((pbus_lanes_t)1u << ((branch) * 3 + (idx)))
#define PBUS_ALL                ((pbus_lanes_t)((1u << PBUS_NUM_LANES) - 1))
#define PBUS_POS1               (PBUS_LANE(0,0) | PBUS_LANE(1,0) | PBUS_LANE(2,0)) /* A1 B1 C1 */
#define PBUS_POS2               (PBUS_LANE(0,1) | PBUS_LANE(1,1) | PBUS_LANE(2,1)) /* A2 B2 C2 */
#define PBUS_POS3               (PBUS_LANE(0,2) | PBUS_LANE(1,2) | PBUS_LANE(2,2)) /* A3 B3 C3 */

#define PBUS_MAX_XFER           32           /* max data bytes per transaction */

/* Per-lane data buffer: b[lane][byte] */
typedef struct {
    uint8_t b[PBUS_NUM_LANES][PBUS_MAX_XFER];
} pbus_buf_t;

esp_err_t pbus_init(uint32_t freq_hz);
void      pbus_set_freq(uint32_t freq_hz);
uint32_t  pbus_get_freq(void);

/* Bus states around rail switching. */
void pbus_park(void);       /* rail off: SCL low, SDA released (no back-powering) */
void pbus_idle(void);       /* rail on : SCL high, SDA released */
void pbus_recover(void);    /* 9 clocks + STOP on all lanes */
bool pbus_is_parked(void);  /* while parked every transaction returns 0 lanes */

/* Returns lanes that ACKed the address. */
pbus_lanes_t pbus_probe(pbus_lanes_t lanes, uint8_t addr7);

/* Register write with per-lane data. Returns lanes that ACKed every byte. */
pbus_lanes_t pbus_write(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                        const pbus_buf_t *data, size_t len);

/* Register write with the same bytes on all lanes. */
pbus_lanes_t pbus_write_same(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                             const uint8_t *data, size_t len);

/* Register read (write reg, repeated START, read len). Returns lanes that
 * ACKed both address phases; data of other lanes is undefined (0xFF). */
pbus_lanes_t pbus_read(pbus_lanes_t lanes, uint8_t addr7, uint8_t reg,
                       pbus_buf_t *out, size_t len);

/* Helpers */
const char *pbus_lane_name(int lane);                 /* "A1".."C3" */
int         pbus_lanes_format(pbus_lanes_t l, char *buf, size_t n);
bool        pbus_lanes_parse(const char *s, pbus_lanes_t *out); /* all|A|B2|A1,C3|0x1ff */
