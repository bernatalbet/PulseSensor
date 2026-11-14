/*
 * LSM6DSO on the dedicated hardware I2C (IO8/IO9, always-on rail).
 * Phase 1: bus + detection only. Data/FIFO and wake gesture come later.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#define IMU_ADDR_SA0_LOW    0x6A
#define IMU_ADDR_SA0_HIGH   0x6B
#define IMU_REG_WHO_AM_I    0x0F
#define IMU_WHO_AM_I_VAL    0x6C

esp_err_t imu_init(void);               /* bus + probe both addresses */
uint8_t   imu_addr(void);               /* 0 if not found */
esp_err_t imu_read(uint8_t reg, uint8_t *buf, size_t len);
esp_err_t imu_write(uint8_t reg, uint8_t val);

/* Streaming config: accel +-4 g, gyro 500 dps, both 208 Hz, BDU. */
#define IMU_ACC_MG_PER_LSB      0.122f
#define IMU_GYR_MDPS_PER_LSB    17.5f
esp_err_t imu_config_stream(void);
esp_err_t imu_power_down(void);
/* raw[0..2] = accel X,Y,Z, raw[3..5] = gyro X,Y,Z */
esp_err_t imu_read_raw(int16_t raw[6]);

/* Flip-wake mode (deep sleep): accel 26 Hz low-power, 6D orientation change ->
 * INT1 (latched, active high) = ACCEL_WU. Reading D6D_SRC clears the latch. */
#define IMU_D6D_IA      0x40    /* event flag */
#define IMU_D6D_ZH      0x20    /* Z axis up   */
#define IMU_D6D_ZL      0x10    /* Z axis down */
esp_err_t imu_config_flip_wake(void);
esp_err_t imu_read_d6d(uint8_t *src);
