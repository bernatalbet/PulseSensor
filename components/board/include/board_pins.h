/*
 * PulseSensor board pin map (ESP32-S3-MINI-1-N8).
 * Single source of truth for every GPIO. See docs/System.md.
 */
#pragma once

/* ---- Wake sources (RTC GPIOs, EXT1 any-high) ---- */
#define PIN_ACCEL_WU        1   /* LSM6DSO INT, active high */
#define PIN_USB_PRESENT     2   /* VBUS / 2, high = USB connected */

/* ---- Power ---- */
#define PIN_VCC_EN          4   /* Sensor/motor rail, ACTIVE LOW (ext. 200k pull-up) */
#define PIN_BATT_GATE       5   /* Idle HIGH, negative pulse connects VBAT divider */
#define PIN_BATT_ADC        6   /* ADC1_CH5, VBAT / 2 */
#define PIN_BAT_CHG_EN      7   /* BQ24040 TS: Hi-Z = charge, LOW = inhibit */

/* ---- IMU (hardware I2C) ---- */
#define PIN_IMU_SDA         8
#define PIN_IMU_SCL         9

/* ---- LEDs (LEDC) ---- */
#define PIN_LED_G           10
#define PIN_LED_R           11
#define LED_ACTIVE_HIGH     1

/* ---- Motors (MCPWM), TMI8118: LL=coast, HH=brake ---- */
#define PIN_M1_L            12  /* Branch A */
#define PIN_M1_R            13
#define PIN_M2_L            14  /* Branch B */
#define PIN_M2_R            15
#define PIN_M3_L            16  /* Branch C */
#define PIN_M3_R            17

/* ---- Parallel bit-banged I2C (all in GPIO bank 1: GPIO32..53) ----
 * Lane index 0..8 = A1,A2,A3,B1,B2,B3,C1,C2,C3 = GPIO34..42 (contiguous). */
#define PIN_PBUS_SCL        33  /* push-pull + 200R series, shared by 15 sensors */
#define PIN_PBUS_SDA_FIRST  34  /* lane 0 (A1) */
#define PBUS_NUM_LANES      9

/* Branches A, B, C (mapping to Cun/Guan/Chi set by the mechanical layout) */
#define NUM_BRANCHES        3
