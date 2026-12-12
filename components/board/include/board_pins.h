/*
 * PulseSensor board pin map (ESP32-S3-MINI-1-N8).
 * Single source of truth for every GPIO. See docs/System.md.
 */
#pragma once

/* ---- Wake sources (RTC GPIOs, EXT1 any-high) ---- */
#define PIN_ACCEL_WU        1   /* LSM6DSV INT, active high */
#define PIN_USB_PRESENT     2   /* VBUS / 2, high = USB connected */

/* ---- Power ---- */
#define PIN_VCC_EN          4   /* Sensor/motor rail, ACTIVE LOW (ext. 200k pull-up) */
#define PIN_BATT_GATE       5   /* Idle HIGH, negative pulse connects VBAT divider */
#define PIN_BATT_ADC        6   /* ADC1_CH5, VBAT / 2 */
#define PIN_BAT_CHG_EN      7   /* BQ24040 TS: Hi-Z = charge, LOW = inhibit */
#define PIN_BAT_CHG         18  /* BQ24040 CHG, open-drain, LOW = charging */

/* Sensor rail ramp: VCC_EN drives the P-MOS gate through 200k into 1 uF
 * (tau = 200 ms), so the rail comes up slowly and the DC-DC never sees an
 * inrush peak. Nothing may drive a switched-rail input high (SCL, motor
 * inputs) before the rail is up. 2 tau -> gate ~0.4 V, V_GS ~ -2.7 V. */
#define RAIL_RAMP_MS        400

/* ---- IMU (hardware I2C) ---- */
#define PIN_IMU_SDA         8
#define PIN_IMU_SCL         9

/* ---- LEDs (LEDC) ---- */
#define PIN_LED_G           10
#define PIN_LED_R           11
#define LED_ACTIVE_HIGH     0   /* rev 1: LEDs sink into the GPIO (active low) */

/* ---- Motors (MCPWM), TMI8118: LL=coast, HH=brake ---- */
#define PIN_M1_L            16  /* Branch A */
#define PIN_M1_R            17
#define PIN_M2_L            14  /* Branch B */
#define PIN_M2_R            15
#define PIN_M3_L            12  /* Branch C */
#define PIN_M3_R            13

/* ---- Parallel bit-banged I2C (all in GPIO bank 1: GPIO32..53) ----
 * Lane index 0..8 = A1,A2,A3,B1,B2,B3,C1,C2,C3, where the digit is the PHYSICAL
 * position of the pressure sensor along the arm (1 = first, 2 = middle, 3 = last).
 * The schematic nets are numbered differently: net SDA3 (pressure sensor + platform
 * TMAG) reaches the MIDDLE sensor, net SDA2 the last one (checked by pressing each
 * sensor, 2026-12-12). Lane n = position n, so the platform TMAG sits on lane 2.
 * The pins span GPIO34..42 in a permuted order; pbus maps lanes <-> pad bits. */
#define PIN_PBUS_SCL        33  /* push-pull + 200R series, shared by 15 sensors */
#define PIN_SDA_A1          34  /* net SDA_A1: P1 + shaft TMAG */
#define PIN_SDA_A2          35  /* net SDA_A3: P(middle) + platform TMAG */
#define PIN_SDA_A3          36  /* net SDA_A2: P(last) */
#define PIN_SDA_B1          39
#define PIN_SDA_B2          37  /* net SDA_B3 */
#define PIN_SDA_B3          38  /* net SDA_B2 */
#define PIN_SDA_C1          42
#define PIN_SDA_C2          40  /* net SDA_C3 */
#define PIN_SDA_C3          41  /* net SDA_C2 */
#define PBUS_SDA_PINS       { PIN_SDA_A1, PIN_SDA_A2, PIN_SDA_A3, \
                              PIN_SDA_B1, PIN_SDA_B2, PIN_SDA_B3, \
                              PIN_SDA_C1, PIN_SDA_C2, PIN_SDA_C3 }
#define PBUS_NUM_LANES      9

/* Branches A, B, C (mapping to Cun/Guan/Chi set by the mechanical layout) */
#define NUM_BRANCHES        3
