/*
 * Per-branch motor control + safety, run at 200 Hz from the sampling task.
 *
 * Positions (mm), + = cord wound / platform toward the wrist:
 *   x_shaft : cord position from the calibrated shaft angle (what the motor wound)
 *   x_plat  : platform position from the platform sensor (where the arm really is)
 *   0 = top (released, cord just taut), travel = bottom stop (from calibration)
 *
 * Guards (need both calibrations):
 *   slack     : x_plat - x_shaft > slack_mm  -> RETENSION (wind until they agree)
 *   breakaway : x_shaft - x_plat > brk_mm    -> brake, latch fault, IDLE
 *   overpress : pressure DC > pmax_hpa       -> RELIEF (release) or brake
 *   stall     : duty applied, shaft not turning -> back off 300 ms, flag
 *
 * Force (N) is estimated from the pressure DC or from the cord stretch
 * (x_shaft - x_plat), both calibrated against a scale (rubber on a microscale).
 */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "sense.h"

typedef enum {
    CTRL_IDLE = 0,      /* control does not drive the motor (manual jog allowed) */
    CTRL_POS,           /* hold a cord position */
    CTRL_PRESS,         /* hold a DC pressure (moves the position target) */
    CTRL_RETENSION,     /* automatic: slack detected, winding back */
    CTRL_RELIEF,        /* automatic: overpressure / overload, releasing */
    CTRL_FORCE,         /* hold a force in N (needs the force calibration) */
} ctrl_mode_t;

#define CF_SLACK        0x01
#define CF_BREAKAWAY    0x02    /* latched */
#define CF_STALL        0x04
#define CF_OVERPRESS    0x08    /* pressure > pmax or force > fmax */
#define CF_NOCAL        0x10
#define CF_SENSOR       0x20
#define CF_RANGE        0x40
#define CF_WDT          0x80

typedef struct {
    ctrl_mode_t mode;
    uint8_t fault;
    bool cal_shaft, cal_plat;
    bool have_xs, have_xp;
    float x_shaft, x_plat, x_target;
    float p_dc, p_target, p0;
    bool p0_ok;
    float duty;                 /* applied, -1..1 motor sign */
    float travel_mm;
    bool cal_force, have_f;
    float f_est, f_target;      /* N */
} ctrl_status_t;

esp_err_t ctrl_init(void);                  /* loads calibration from NVS, hooks the sense task */
void      ctrl_on_slot(sense_sample_t *s);

esp_err_t ctrl_idle(int b);                 /* brake, IDLE */
esp_err_t ctrl_pos(int b, float mm);
esp_err_t ctrl_press(int b, float hpa);
esp_err_t ctrl_force(int b, float newton);
void      ctrl_clear(int b);                /* clear faults */
void      ctrl_release_branch(int b);       /* manual motor command: hand the motor over */
void      ctrl_all_idle(void);
void      ctrl_link_lost(void);             /* host gone: branches under control go back to the top */
void      ctrl_zero(void);                  /* re-capture pressure baselines */
void      ctrl_guard(bool on);
bool      ctrl_guard_enabled(void);
void      ctrl_set_wdt(uint32_t ms);
uint32_t  ctrl_get_wdt(void);
void      ctrl_ping(void);
void      ctrl_get_status(int b, ctrl_status_t *st);
const char *ctrl_mode_name(ctrl_mode_t m);

esp_err_t ctrl_param_set(const char *name, float v);
int       ctrl_params_format(char *buf, size_t n);

/* Calibration upload (staged, then committed + saved to NVS) */
esp_err_t ctrl_cal_shaft(int b, float xc, float zc, float a, float bb, float rot);
esp_err_t ctrl_cal_lut(int b, int start, const int16_t *v, int n);          /* 0.01 deg */
esp_err_t ctrl_cal_plat(int b, int sign, const float axis[3], const float center[3],
                        float top_deg, float travel_mm, int n);
esp_err_t ctrl_cal_tab(int b, int start, const float *mm, const float *sig, int n);
esp_err_t ctrl_cal_force(int b, int src, int np, int ns);                   /* src 0 = pressure, 1 = stretch */
esp_err_t ctrl_cal_force_off(int b);                                        /* disable the force calibration */
esp_err_t ctrl_cal_ftab(int b, bool stretch, int start, const float *x, const float *f, int n);
esp_err_t ctrl_cal_commit(int b, char *why, size_t n);
esp_err_t ctrl_cal_clear(int b);
int       ctrl_cal_format(int b, char *buf, size_t n);
