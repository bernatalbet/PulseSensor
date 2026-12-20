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
 *   breakaway : x_shaft - x_plat > brk_mm    -> UNWIND: release the cord until shaft and
 *               platform agree again (the protection platform can drop back onto its
 *               magnets), then brake, IDLE, fault cleared. If it can't (still lifted,
 *               shaft blocked): brake, fault latched, IDLE
 *   overpress : pressure DC > pmax_hpa       -> RELIEF (release) or brake
 *   stall     : duty at its cap (dmax while positioning), shaft not turning -> back off 300 ms, flag
 *
 * Force (N) is estimated from the pressure DC, calibrated against a scale (rubber on a
 * load cell). The cord stretch x_shaft - x_plat is not a force estimate (friction in the
 * cord path makes it ~1 N apart pressing vs releasing); it only feeds the guards above.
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
    CTRL_PROBE,         /* calibration: drive at a fixed duty until an end condition (ctrl_probe) */
    CTRL_WAVE,          /* follow a sine, 120 deg between branches (ctrl_wave) */
    CTRL_UNWIND,        /* automatic: arm not following the cord, releasing until they agree */
} ctrl_mode_t;

/* Probe end conditions (why the last probe stopped). */
typedef enum {
    PROBE_NONE = 0,     /* never run / running */
    PROBE_STILL,        /* shaft turned but the arm (platform TMAG) did not: limit reached */
    PROBE_MOVED,        /* the arm started to move (until = move) */
    PROBE_STALL,        /* shaft did not turn (friction or full tension) */
    PROBE_ANGLE,        /* angle budget used */
    PROBE_TIMEOUT,
    PROBE_ABORT,        /* sensor error / sampling stopped / taken over */
    PROBE_RISE,         /* until=still|move: the arm field grew, i.e. the arm went UP while the
                         * probe should be winding (wrong tension sign): brake before slack */
} probe_end_t;

typedef enum { PROBE_UNTIL_NONE = 0, PROBE_UNTIL_STILL, PROBE_UNTIL_MOVE } probe_until_t;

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
    probe_end_t probe_end;
    float probe_deg;            /* shaft angle turned by the last probe (deg, >= 0) */
} ctrl_status_t;

esp_err_t ctrl_init(void);                  /* loads calibration from NVS, hooks the sense task */
void      ctrl_on_slot(sense_sample_t *s);

esp_err_t ctrl_idle(int b);                 /* brake, IDLE */
esp_err_t ctrl_pos(int b, float mm);
esp_err_t ctrl_press(int b, float hpa);
esp_err_t ctrl_force(int b, float newton);
/* Waving on every fully calibrated branch: 0 (top) .. stroke_mm (limited to the travel of each
 * branch) and back, one cycle per period_s, 120 deg between branches. Runs until another
 * command takes the branch. All or nothing: refused if one of them has a latched breakaway. */
#define CTRL_WAVE_STROKE_MM 3.0f
#define CTRL_WAVE_PERIOD_S  4.0f
esp_err_t ctrl_wave(float stroke_mm, float period_s);
/* Calibration probe (needs the shaft calibration and sampling running; no platform
 * calibration). Drives at duty (-1..1, motor sign) and brakes, within one 80 ms window,
 * when: the shaft stalls (< 1 deg / 80 ms); until=still: the shaft turned >= 3 deg but the
 * arm field changed less than half of what it changes for that shaft angle while it follows
 * the cord (rate learned since the last until=move probe; windows where that expected change
 * is < 2 x b_thr_mT are too slow to tell and are skipped; before the rate is known: < b_thr_mT);
 * until=move: the arm field changed > b_thr_mT; max_deg of shaft angle is used; or max_ms.
 * until=still|move (winding): |B| of the arm field rose > max(1 mT, 4 x b_thr_mT) above its
 * value at the start = the arm went up (the field is strongest at the top) -> PROBE_RISE. */
esp_err_t ctrl_probe(int b, float duty, uint32_t max_ms, float max_deg, float b_thr_mT, probe_until_t until);
const char *ctrl_probe_end_name(probe_end_t e);
void      ctrl_clear(int b);                /* clear faults */
/* Bring the cord and the arm back together, then idle with the faults cleared:
 *   loose cord (spool unwound further than the arm is): wind until it is taut;
 *   arm behind the cord (protection platform lifted): unwind until they agree.
 * Raises the duty while the shaft does not turn; gives up on a stall. */
esp_err_t ctrl_rewind(int b);               /* ESP_ERR_NOT_FOUND: they already agree */
void      ctrl_release_branch(int b);       /* manual motor command: hand the motor over */
void      ctrl_all_idle(void);               /* hand all motors over (does not stop them) */
void      ctrl_stop_all(void);               /* all IDLE + brake */
bool      ctrl_manual_needs_sampling(int b); /* calibrated + guard on: manual jogs are watched */

/* Parking (arms to the top, x = 0) needs sampling running. begin: start it on every fully
 * calibrated branch, returns the branch mask; pending: branches still on their way. */
uint8_t   ctrl_park_begin(void);
uint8_t   ctrl_park_pending(uint8_t mask);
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
/* sign: duty sign that winds the cord; asign: direction the calibrated shaft angle moves
 * while winding (the motor polarity and the shaft magnet orientation are independent). */
esp_err_t ctrl_cal_plat(int b, int sign, int asign, const float axis[3], const float center[3],
                        float top_deg, float travel_mm, int n);
esp_err_t ctrl_cal_tab(int b, int start, const float *mm, const float *sig, int n);
esp_err_t ctrl_cal_force(int b, int np);                                   /* pressure DC table, np points */
esp_err_t ctrl_cal_force_off(int b);                                        /* disable the force calibration */
esp_err_t ctrl_cal_ftab(int b, int start, const float *x, const float *f, int n);
esp_err_t ctrl_cal_commit(int b, char *why, size_t n);
esp_err_t ctrl_cal_clear(int b);
int       ctrl_cal_format(int b, char *buf, size_t n);
/* The active shaft calibration, as uploaded: e = xc, zc, a, b, rot; lut in 0.01 deg. The host
 * reads it back for the platform run, so that run needs no shaft file on the PC.
 * ESP_ERR_NOT_FOUND: no shaft calibration. */
#define CTRL_SHAFT_LUT_N 256
esp_err_t ctrl_cal_shaft_get(int b, float e[5], int16_t lut[CTRL_SHAFT_LUT_N]);
