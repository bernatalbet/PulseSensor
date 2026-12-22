#include "ctrl.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "board_pins.h"
#include "lps28dfw.h"
#include "motor.h"
#include "tmag5273.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "nvs.h"

static const char *TAG = "ctrl";

#define R_SPOOL_MM      2.0f
#define LUT_N           256
#define TAB_MAX         64
#define DT              (SENSE_SLOT_US / 1e6f)
#define KB              (TMAG_FULL_SCALE_MT / 32768.0f)
#define HIST_N          20          /* 100 ms of shaft angle history (stall) */
#define P0_FRAMES       100         /* 0.5 s baseline average */
#define CAL_MAGIC       0x50534332u /* "PSC2" (adds force) */
#define FT_MAX          16          /* force table points */
#define DEG2RAD         ((float)M_PI / 180.0f)
#define LIMIT_MM        0.2f        /* hard stop this far beyond the calibrated bottom */
#define BOTTOM_MARGIN_MM 0.2f       /* targets stay this far above the calibrated bottom: the
                                     * platform calibration ends on the mechanical stop, and a
                                     * target there would only stall the motor against it */
#define MANUAL_SLACK_MM 1.0f        /* manual jogs may unwind at most this far above the top */
#define PARK_TOL_MM     0.15f
#define REWIND_DMAX     0.90f       /* ctrl_rewind: the cord is loose, only friction to overcome */
#define UNWIND_EXTRA_MM 0.5f        /* unwind at most this much beyond the largest mismatch seen */
#define RT_BOOST        0.005f      /* duty added per slot while re-tensioning and not turning */
#define PR_N            16          /* probe window: 80 ms */
#define PR_RISE_MT      1.0f        /* minimum |B| rise of the arm field that means "arm went up" */
#define PR_STALL_DEG    1.0f        /* less shaft motion than this per window = stall */
#define PR_STILL_DEG    3.0f        /* "arm still" needs at least this much shaft motion per window
                                     * (~0.1 mm of cord: the arm would clearly move) */

typedef struct {
    /* shaft: ellipse + LUT (correction at bin centers phi = -pi + (i + 0.5) * 2pi / N) */
    float xc, zc, a, b, rot;
    int16_t lut[LUT_N];             /* 0.01 deg */
    uint8_t shaft_ok;
    /* platform */
    int8_t sign;                    /* motor duty sign that winds the cord */
    int8_t asign;                   /* direction the calibrated shaft angle moves while winding
                                     * (rev 1: opposite to the duty sign). Sits in the padding
                                     * before axis[]: blobs saved before it existed read 0 -> sign */
    float axis[3], center[3];
    float top_deg;                  /* calibrated (wrapped) shaft angle at the top */
    float travel_mm;
    uint8_t n;
    float tab_mm[TAB_MAX], tab_sig[TAB_MAX];   /* tab_sig strictly increasing */
    uint8_t plat_ok;
    /* force (rubber on a scale): from the pressure DC */
    uint8_t f_src;                  /* unused (was: 1 = from cord stretch), kept for the stored layout */
    uint8_t fp_n, fs_n;             /* fs_n: unused, as f_src */
    float fp_x[FT_MAX], fp_N[FT_MAX];          /* p_dc (hPa) -> N, x increasing */
    float fs_x[FT_MAX], fs_N[FT_MAX];          /* unused (cord stretch table: friction in the cord path
                                                * made it 1 N apart up vs down), kept for the layout */
    uint8_t force_ok;
} cal_data_t;

typedef struct {
    uint32_t magic;
    uint32_t size;
    cal_data_t d;
} cal_blob_t;

typedef struct {
    ctrl_mode_t mode, prev_mode;
    uint8_t fault;
    bool est_init;
    float ang_prev, unw, top_unw;
    bool have_xs, have_xp;
    float x_shaft, x_plat, x_target;
    float rt_x0;                    /* x_shaft when re-tensioning started */
    float rt_max, rt_dmax, rt_boost;    /* most cord to wind (mm), duty cap, duty added so far */
    float pos_boost;                /* position loop: friction duty added while the shaft is stuck */
    int8_t pos_dir;                 /* direction the position loop last drove (+1 wind, -1 release) */
    bool pos_held;                  /* arrived: braked until the error leaves 2x the deadband */
    float wv_x0;                    /* cord position when the waving started */
    bool unwind_hold;               /* no automatic unwind until clear / rewind / a new move
                                     * (it gave up, or it was stopped by the user) */
    float gap_ref;                  /* x_plat - x_shaft (>= 0) when the move started, only lowered
                                     * since: the arm sensor's offset near the bottom (up to ~0.3 mm)
                                     * must not look like slack */
    float p_dc, p_target;
    double p0_acc;
    int p0_n;
    float p0;
    bool p0_ok;
    float u;                        /* tension-positive duty after slew */
    float hist[HIST_N];
    int hist_i, hist_n;
    int stall_cnt, cool_cnt;
    bool brake_req;
    float applied;                  /* last motor duty sent (motor sign) */
    bool applied_valid;
    float f_est, f_target;          /* N */
    bool have_f;
    float p_fast, f_fast;           /* the same, low-passed only tau 30 ms: stops a fast move in time */
    /* press / force: approach, steps from the measured stiffness, hold (seek_slot) */
    uint8_t sk_phase;
    int8_t sk_dir;                  /* +1: more pressure (wind), -1: less */
    bool sk_contact, sk_stopped, sk_stuck;
    float sk_x0, sk_y0;             /* cord position and value when the approach started */
    float sk_ckx;                   /* moving: cord position at the last progress check */
    float sk_xp, sk_yp;             /* previous point (settled, or where the approach saw contact) */
    float sk_k;                     /* stiffness: value per mm of cord, 0 = unknown */
    ctrl_mode_t sk_kmode;           /* the mode (units) sk_k was measured in */
    float sk_g[2];                  /* fine moves: mm of cord per ms of pulse [wind, release], 0 = unknown */
    float sk_px0;                   /* cord position before the last pulse */
    float sk_probe;                 /* mm of the next pulse that measures the stiffness */
    int sk_pms;                     /* ms of the last pulse, 0 = the last move was not one */
    int sk_preq, sk_pwait;          /* pulse to send (ms); slots to wait for it */
    bool sk_track;                  /* the move was a hold correction: back to hold after it */
    float sk_avg;                   /* hold: value averaged over the pulse and slow waves (htau) */
    float sk_sum;                   /* settling: sum of the fast value */
    int sk_cnt;
    float sk_rip;                   /* pulse ripple of the fast value while braked */
    int sk_t, sk_mt, sk_n;          /* slots settled / in hold; slots moving; steps */
    int sk_bt;                      /* hold: slots far off the target */
    float bp[3];                    /* platform (arm) field, mT, latest slot */
    /* probe */
    float pr_duty, pr_max_deg, pr_bthr, pr_unw0, pr_deg;
    float pr_bmag0;                 /* |B| of the arm field when the probe started */
    float pr_k;                     /* learned arm field change per shaft degree (mT/deg), 0 = unknown */
    int pr_slots, pr_max_slots, pr_i;
    probe_until_t pr_until;
    probe_end_t pr_end;
    float pr_a[PR_N], pr_b[PR_N][3];
} br_t;

typedef struct {
    float kp, dmin, dmax, slew, deadband;
    float slack, brk, pmax, relief, retension;
    float stall_duty, stall_deg, stall_ms;
    float fmax;
    float sfrac, sgain, settle, stol, sstep;
    float track, htau, hstep;
} cfg_t;

static cfg_t s_cfg = {
    .kp = 0.6f,          /* duty per mm of error */
    .dmin = 0.30f,       /* friction breakaway duty (rev 1 gearmotors: 25-30 % from rest) */
    .dmax = 0.70f,
    .slew = 0.02f,       /* duty change per 5 ms slot */
    .deadband = 0.03f,   /* mm */
    .slack = 0.30f,      /* mm */
    .brk = 1.00f,        /* mm */
    .pmax = 1000.0f,     /* hPa: zeroed pressure (or above the baseline without a zero) */
    .relief = 0.40f,
    .retension = 0.30f,
    .stall_duty = 0.30f,
    .stall_deg = 0.5f,   /* per 100 ms */
    .stall_ms = 400.0f,
    .fmax = 8.0f,        /* N */
    /* press / force */
    .sfrac = 0.5f,       /* approach at full speed until this fraction of the change is seen */
    .sgain = 0.7f,       /* fraction of the step the measured stiffness asks for (from below) */
    .settle = 1.0f,      /* s braked after each move; the value is the mean of its last 0.85 s */
    .stol = 0.04f,       /* tolerance, fraction of the target (at least 2 hPa / 0.03 N) */
    .sstep = 1.5f,       /* largest step, mm */
    .track = 1.0f,       /* 1: while holding, correct slow drifts with small pulses; 0: never move */
    .htau = 8.0f,        /* s: holding, the value is averaged this long (pulse, Mayer waves ~0.1 Hz) */
    .hstep = 0.02f,      /* a hold correction changes the value by at most this fraction of the target */
};

typedef struct {
    const char *name;
    float *v;
    float lo, hi;
} param_t;

static const param_t s_params[] = {
    {"kp", &s_cfg.kp, 0, 10},             {"dmin", &s_cfg.dmin, 0, 0.9f},
    {"dmax", &s_cfg.dmax, 0.05f, 0.95f},  {"slew", &s_cfg.slew, 0.001f, 1},
    {"deadband", &s_cfg.deadband, 0, 2},  {"slack", &s_cfg.slack, 0.05f, 5},
    {"brk", &s_cfg.brk, 0.1f, 10},        {"pmax", &s_cfg.pmax, 1, 3000},
    {"relief", &s_cfg.relief, 0.05f, 0.95f}, {"retension", &s_cfg.retension, 0.05f, 0.95f},
    {"stall_duty", &s_cfg.stall_duty, 0.05f, 1}, {"stall_deg", &s_cfg.stall_deg, 0, 20},
    {"stall_ms", &s_cfg.stall_ms, 50, 5000},
    {"fmax", &s_cfg.fmax, 0.1f, 50},
    {"sfrac", &s_cfg.sfrac, 0.2f, 0.9f},  {"sgain", &s_cfg.sgain, 0.1f, 1.5f},
    {"settle", &s_cfg.settle, 0.1f, 5},   {"stol", &s_cfg.stol, 0.005f, 0.5f},
    {"sstep", &s_cfg.sstep, 0.1f, 10},
    {"track", &s_cfg.track, 0, 1},        {"htau", &s_cfg.htau, 1, 60},
    {"hstep", &s_cfg.hstep, 0.005f, 0.2f},
};

static cal_data_t s_cal[NUM_BRANCHES];
static cal_data_t s_stage[NUM_BRANCHES];
static bool s_staging[NUM_BRANCHES];                    /* stage started from the active set */
static bool s_up_shaft[NUM_BRANCHES], s_up_plat[NUM_BRANCHES], s_up_force[NUM_BRANCHES];
static uint32_t s_stage_lut[NUM_BRANCHES][LUT_N / 32];  /* written-bins bitmap */
static uint64_t s_stage_tab[NUM_BRANCHES];
static uint32_t s_stage_fp[NUM_BRANCHES];
static br_t s_br[NUM_BRANCHES];
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_guard = true;
static volatile uint32_t s_wdt_ms;
static volatile int64_t s_last_ping;
/* waving: common to the 3 branches, so they stay 120 deg apart whatever one of them does */
static float s_wave_mm, s_wave_dph;     /* stroke; cycles per slot */
static float s_wave_ph, s_wave_in;      /* phase 0..1; fade-in 0..1 (first cycle) */

/* ------------------------------------------------------------------ math */

static float wrap180(float d)
{
    while (d > 180.0f) {
        d -= 360.0f;
    }
    while (d <= -180.0f) {
        d += 360.0f;
    }
    return d;
}

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* deepest target a branch is driven to (pos, press, force, wave) */
static float x_bottom(const cal_data_t *c) { return fmaxf(0.0f, c->travel_mm - BOTTOM_MARGIN_MM); }

static float shaft_angle_deg(const cal_data_t *c, float x, float z)
{
    float cs = cosf(c->rot), sn = sinf(c->rot);
    float dx = x - c->xc, dz = z - c->zc;
    float u = (dx * cs + dz * sn) / c->a;
    float w = (-dx * sn + dz * cs) / c->b;
    float phi = atan2f(w, u);
    float pos = (phi + (float)M_PI) / (2.0f * (float)M_PI) * LUT_N - 0.5f;
    int i0 = (int)floorf(pos);
    float f = pos - (float)i0;
    int ia = ((i0 % LUT_N) + LUT_N) % LUT_N, ib = (ia + 1) % LUT_N;
    float corr = ((float)c->lut[ia] * (1.0f - f) + (float)c->lut[ib] * f) * 0.01f;
    return wrap180(phi / DEG2RAD + corr);
}

static inline float ang_sign(const cal_data_t *c)
{
    return (c->asign == 1 || c->asign == -1) ? (float)c->asign : (float)c->sign;
}

static float plat_mm(const cal_data_t *c, const float B[3])
{
    float s = 0;
    for (int i = 0; i < 3; i++) {
        s += (B[i] - c->center[i]) * c->axis[i];
    }
    const int n = c->n;
    /* Outside the table: extrapolate with the overall slope (a flat end segment must not
     * blow up the estimate), limited to 1 mm beyond the ends. */
    const float slope = (c->tab_mm[n - 1] - c->tab_mm[0]) / (c->tab_sig[n - 1] - c->tab_sig[0]);
    if (s <= c->tab_sig[0]) {
        return fmaxf(c->tab_mm[0] + (s - c->tab_sig[0]) * slope, c->tab_mm[0] - 1.0f);
    }
    if (s >= c->tab_sig[n - 1]) {
        return fminf(c->tab_mm[n - 1] + (s - c->tab_sig[n - 1]) * slope, c->tab_mm[n - 1] + 1.0f);
    }
    int k = 0;
    while (k < n - 2 && s > c->tab_sig[k + 1]) {
        k++;
    }
    float f = (s - c->tab_sig[k]) / (c->tab_sig[k + 1] - c->tab_sig[k]);
    return c->tab_mm[k] + f * (c->tab_mm[k + 1] - c->tab_mm[k]);
}

/* Piecewise linear y(x), x strictly increasing; linear extrapolation with the end segments. */
static float interp_tab(const float *x, const float *y, int n, float v)
{
    int k = 0;
    if (v >= x[n - 1]) {
        k = n - 2;
    } else {
        while (k < n - 2 && v > x[k + 1]) {
            k++;
        }
    }
    return y[k] + (v - x[k]) * (y[k + 1] - y[k]) / (x[k + 1] - x[k]);
}

/* Position control of any kind: the control drives towards a target. */
static bool mode_driving(ctrl_mode_t m)
{
    return m == CTRL_POS || m == CTRL_PRESS || m == CTRL_FORCE || m == CTRL_WAVE;
}

/* A new target (or a new way of producing one): the position loop starts afresh. */
static void pos_reset(br_t *r)
{
    r->pos_boost = 0;
    r->pos_dir = 0;
    r->pos_held = false;
}

/* Shaft not turning: less than stall_deg over the last 100 ms. */
static bool shaft_stuck(const br_t *r)
{
    return r->hist_n >= HIST_N && fabsf(r->unw - r->hist[r->hist_i]) < s_cfg.stall_deg;
}

static void retension_begin(br_t *r, ctrl_mode_t back, float max_mm, float dmax)
{
    r->prev_mode = back;
    r->mode = CTRL_RETENSION;
    r->rt_x0 = r->x_shaft;
    r->rt_max = max_mm;
    r->rt_dmax = dmax;
    r->rt_boost = 0;
}

/* The arm is behind the cord (protection platform lifted): release the cord until both agree,
 * so the platform can drop back onto its magnets. Only ever releases, never past the arm. */
static void unwind_begin(br_t *r, float max_mm, float dmax)
{
    r->mode = CTRL_UNWIND;
    r->rt_x0 = r->x_shaft;
    r->rt_max = max_mm;
    r->rt_dmax = dmax;
    r->rt_boost = 0;
    r->stall_cnt = r->cool_cnt = 0;
    r->u = 0;
    r->applied_valid = false;
}

/* Waving target of a branch now. Fades in from where the arm was, without a jump. */
static float wave_target(int b, const br_t *r, const cal_data_t *c)
{
    float ph = 2.0f * (float)M_PI * (s_wave_ph - (float)b / NUM_BRANCHES);
    float x = 0.5f * fminf(s_wave_mm, x_bottom(c)) * (1.0f - cosf(ph));
    return clampf(r->wv_x0 + s_wave_in * (x - r->wv_x0), 0.0f, x_bottom(c));
}

/* ------------------------------------------------------------------ slot */

typedef struct {
    bool act;
    bool brake;
    float duty;
    uint16_t pulse_ms;              /* > 0: drive at duty for this long, then the driver brakes */
} action_t;

static void estimate(int b, br_t *r, const cal_data_t *c, const sense_sample_t *s, bool mag_ok)
{
    /* pressure: mean of the branch's lanes, low-passed (tau 0.3 s). With a stored zero: the
     * zeroed pressure, the same the host plots (the zero can't change while a branch is
     * controlled). Without: relative to a baseline taken when the sampling starts. */
    float sum = 0, sum_z = 0;
    int cnt = 0;
    bool zeroed = false;
    const float k = 1.0f / lps28_lsb_per_hpa();
    for (int i = 0; i < 3; i++) {
        int l = b * 3 + i;
        if (!((s->p_nack | s->p_stale) & (1u << l))) {  /* stale: e.g. 0 in the first slot */
            sum += (float)s->p_abs[l] * k;
            sum_z += (float)s->p[l] * k;
            zeroed |= s->p[l] != s->p_abs[l];
            cnt++;
        }
    }
    if (cnt) {
        float mean = sum / (float)cnt;
        if (zeroed) {
            mean = sum_z / (float)cnt;
            r->p0 = 0;                              /* the stored zero is the reference */
            if (!r->p0_ok) {
                r->p0_ok = true;
                r->p_dc = r->p_fast = mean;
            }
        }
        if (!r->p0_ok) {
            r->p0_acc += mean;
            if (++r->p0_n >= P0_FRAMES) {
                r->p0 = (float)(r->p0_acc / r->p0_n);
                r->p0_ok = true;
                r->p_dc = r->p_fast = 0;
            }
        } else {
            const float a = DT / (0.3f + DT), af = DT / (0.03f + DT);
            r->p_dc += a * ((mean - r->p0) - r->p_dc);
            r->p_fast += af * ((mean - r->p0) - r->p_fast);
        }
    }

    r->have_xs = r->have_xp = false;
    if (!mag_ok) {
        return;
    }
    int ls = b * 3 + SENSE_SHAFT_IDX, lp = b * 3 + SENSE_PLAT_IDX;
    if (c->shaft_ok) {
        float ang = shaft_angle_deg(c, s->mag[ls][0] * KB, s->mag[ls][2] * KB);
        if (!r->est_init) {
            r->ang_prev = r->unw = ang;
            float xdeg = 0;
            if (c->plat_ok) {
                /* the angle is absolute within one turn: pick the turn nearest to the arm */
                const float B[3] = {s->mag[lp][0] * KB, s->mag[lp][1] * KB, s->mag[lp][2] * KB};
                float arm = plat_mm(c, B) / (DEG2RAD * R_SPOOL_MM);
                xdeg = arm + wrap180(ang_sign(c) * (ang - c->top_deg) - arm);
            }
            r->top_unw = r->unw - ang_sign(c) * xdeg;
            r->est_init = true;
            r->hist_n = 0;
        } else {
            r->unw += wrap180(ang - r->ang_prev);
            r->ang_prev = ang;
        }
        r->hist[r->hist_i] = r->unw;
        r->hist_i = (r->hist_i + 1) % HIST_N;
        if (r->hist_n < HIST_N) {
            r->hist_n++;
        }
        if (c->plat_ok) {
            r->x_shaft = ang_sign(c) * (r->unw - r->top_unw) * DEG2RAD * R_SPOOL_MM;
            r->have_xs = true;
        }
    }
    for (int i = 0; i < 3; i++) {
        r->bp[i] = s->mag[lp][i] * KB;
    }
    if (c->plat_ok) {
        r->x_plat = plat_mm(c, r->bp);
        r->have_xp = true;
    }
}

/* One slot of a calibration probe: fixed duty, end checks over the last PR_N slots. */
static void probe_slot(br_t *r, bool mag_ok, action_t *act)
{
    probe_end_t end = PROBE_NONE;
    if (!mag_ok || !r->est_init) {
        end = PROBE_ABORT;
    } else {
        int k = r->pr_i % PR_N;                 /* oldest entry once the window is full */
        if (r->pr_slots >= PR_N) {
            float da = fabsf(r->unw - r->pr_a[k]);
            float d0 = r->bp[0] - r->pr_b[k][0], d1 = r->bp[1] - r->pr_b[k][1], d2 = r->bp[2] - r->pr_b[k][2];
            float db = sqrtf(d0 * d0 + d1 * d1 + d2 * d2);
            float bmag = sqrtf(r->bp[0] * r->bp[0] + r->bp[1] * r->bp[1] + r->bp[2] * r->bp[2]);
            float rise = fmaxf(PR_RISE_MT, 4.0f * r->pr_bthr);
            if (r->pr_until != PROBE_UNTIL_NONE && bmag - r->pr_bmag0 > rise) {
                end = PROBE_RISE;                /* "winding" but the arm went up: releasing */
            } else if (r->pr_until == PROBE_UNTIL_MOVE && db > r->pr_bthr) {
                end = PROBE_MOVED;
            } else if (da < PR_STALL_DEG) {
                end = PROBE_STALL;
            } else if (r->pr_until == PROBE_UNTIL_STILL && da >= PR_STILL_DEG) {
                /* Still = the arm moved much less than it does per shaft degree while it follows
                 * the cord (learned during this sweep), so slow motion is not mistaken for the end. */
                float expect = r->pr_k * da;     /* arm change if it were following */
                bool decide = r->pr_k <= 0 || expect >= 2.0f * r->pr_bthr;    /* else too slow to tell */
                float lim = r->pr_k > 0 ? 0.5f * expect : r->pr_bthr;
                if (decide && db < lim) {
                    end = PROBE_STILL;
                } else if (db > 2.0f * r->pr_bthr) {
                    float k = db / da;
                    r->pr_k = r->pr_k > 0 ? r->pr_k + 0.05f * (k - r->pr_k) : k;
                }
            }
        }
        r->pr_a[k] = r->unw;
        memcpy(r->pr_b[k], r->bp, sizeof(r->bp));
        r->pr_i++;
        r->pr_slots++;
        r->pr_deg = fabsf(r->unw - r->pr_unw0);
        if (!end && r->pr_deg >= r->pr_max_deg) {
            end = PROBE_ANGLE;
        }
        if (!end && r->pr_slots >= r->pr_max_slots) {
            end = PROBE_TIMEOUT;
        }
    }
    act->act = true;
    if (end) {
        r->pr_end = end;
        r->mode = CTRL_IDLE;
        r->u = 0;
        act->brake = true;
    } else {
        act->brake = false;
        act->duty = r->pr_duty;
    }
}

static void estimate_force(br_t *r, const cal_data_t *c)
{
    r->have_f = false;
    if (!c->force_ok) {
        return;
    }
    if (c->fp_n >= 2 && r->p0_ok) {
        /* not limited to >= 0: a zero that drifts negative (temperature) must not cut the
         * pulse flat; the table goes below 0 hPa on the tangent at the origin */
        r->f_est = interp_tab(c->fp_x, c->fp_N, c->fp_n, r->p_dc);
        r->f_fast = interp_tab(c->fp_x, c->fp_N, c->fp_n, r->p_fast);
        r->have_f = true;
    }
}

/* ------------------------------------------------------------------ press / force
 *
 * The force on the wrist grows with the cord position in a way that differs between people
 * and with depth (nothing in the air gap, then the tissue stiffens). So instead of a fixed
 * gain:
 *   approach: (stiffness unknown and far from the target) at full duty towards the bottom
 *             (top when releasing) until the fast value has covered sfrac of the change;
 *   step:     braked for settle s, read the value (mean over the settle window: about one
 *             beat), stiffness = change / cord moved since the previous point (the
 *             approach's point is where it first saw contact), move sgain * error /
 *             stiffness when pressing, all of it when releasing (at most sstep), and again.
 *             Moves of SK_FINE_MM and more are position moves at full duty; smaller ones
 *             are single timed pulses (the driver brakes after them), their length from the
 *             cord each ms of pulse gave before (learned per direction; a pulse that does
 *             not move the cord makes the next one longer). In contact but the stiffness not
 *             known (e.g. after a stop): a small pulse measures it;
 *   hold:     within stol: stay braked. The value averaged over htau (the pulse, slow waves)
 *             still out of 1.5x the band: one pulse that changes it by at most hstep of the
 *             target, then hold again. Far off (4x the band for 2 s: the wrist moved): steps
 *             as above. track = 0: never move.
 * A move is cut short when the fast value passes the target by more than the tolerance and
 * the pulse ripple (measured while braked). A new command keeps the stiffness and the
 * pulse gains if the cord has not moved since (holding, or stopped): it acts from there,
 * also on errors far smaller than a position move. */
enum { SK_START, SK_APPROACH, SK_MOVE, SK_HOLD, SK_PULSE };
#define SK_CONTACT      0.15f       /* contact: this fraction of the change seen */
#define SK_MIN_DX       0.05f       /* mm of cord between two points for a stiffness ... */
#define SK_MIN_DX_FINE  0.025f      /* ... or this, with a change of at least half the tolerance */
#define SK_APPR_MIN     0.10f       /* an approach moves at least this far (mm) before the
                                     * fraction can stop it: a pulse alone must not */
#define SK_LOST_DX      0.30f       /* this much cord and no change: no contact (any more) */
#define SK_KEEP_DX      0.30f       /* a new command keeps the stiffness if the cord is this close */
#define SK_FINE_MM      0.12f       /* smaller moves: one pulse */
#define SK_PROBE_MM     0.04f       /* first pulse to measure the stiffness (doubles if too small) */
#define SK_G0           0.004f      /* mm per ms of pulse before any was measured (4 mm/s) */
#define SK_PULSE_MIN    2           /* ms */
#define SK_PULSE_MAX    40          /* ms */
#define SK_PULSE_SEEN   0.008f      /* mm: less is no motion (shaft angle noise) */
#define SK_SKIP_S       0.15f       /* settling: the first part is left out of the mean */
#define SK_HOLD_S       2.0f        /* hold at least this long before corrections */
#define SK_LOST_TOL     4.0f        /* holding, this many tolerances off for SK_HOLD_S: not a
                                     * drift (the wrist moved): normal steps */
#define SK_RIP_S        3.0f        /* pulse ripple: peak detector decay */
#define SK_MOVE_S       4.0f        /* a step not arrived by then: stop where it is */
#define SK_PROG_S       0.5f        /* moving: less than SK_MIN_DX of cord in this time = blocked */
#define SK_MAX_STEPS    15          /* then hold (the band of the hold is wider) */

static float seek_target(const br_t *r) { return r->mode == CTRL_FORCE ? r->f_target : r->p_target; }

static float seek_value(const br_t *r, bool fast)
{
    if (r->mode == CTRL_FORCE) {
        return fast ? r->f_fast : r->f_est;
    }
    return fast ? r->p_fast : r->p_dc;
}

static float seek_tol(const br_t *r)
{
    return fmaxf(s_cfg.stol * fabsf(seek_target(r)), r->mode == CTRL_FORCE ? 0.03f : 2.0f);
}

/* The fast value is past the target in the direction of the move (a pulse peak is not). */
static bool seek_passed(const br_t *r, float yf)
{
    return r->sk_dir * (yf - seek_target(r)) > seek_tol(r) + r->sk_rip;
}

static void seek_hold(br_t *r, float y)
{
    r->sk_phase = SK_HOLD;
    r->sk_avg = y;
    r->sk_t = r->sk_bt = 0;
    r->sk_track = false;
}

/* Direction to go for error e from here, 0 = nothing to do (also at the ends of the stroke). */
static int seek_dir(br_t *r, const cal_data_t *c, float e)
{
    if (fabsf(e) <= seek_tol(r)) {
        return 0;
    }
    if (e < 0 && r->x_shaft <= 0.02f) {
        return 0;                               /* at the top: nothing left to release */
    }
    if (e > 0 && r->x_shaft >= x_bottom(c) - 0.05f) {
        r->fault |= CF_RANGE;                   /* nothing (more) under the head */
        return 0;
    }
    return e > 0 ? 1 : -1;
}

static void seek_approach(br_t *r, const cal_data_t *c, float y)
{
    const int dir = seek_dir(r, c, seek_target(r) - y);
    if (!dir) {
        seek_hold(r, y);
        return;
    }
    r->sk_dir = (int8_t)dir;
    r->sk_x0 = r->x_shaft;
    r->sk_y0 = y;
    r->sk_xp = r->x_shaft;                      /* replaced by the contact point */
    r->sk_yp = y;
    r->sk_contact = r->sk_stopped = false;
    r->x_target = dir > 0 ? x_bottom(c) : 0.0f;
    r->sk_t = r->sk_mt = 0;
    r->sk_ckx = r->x_shaft;
    r->sk_phase = SK_APPROACH;
    pos_reset(r);
}

/* One timed pulse for about mm of cord in direction dir (sent by control()). */
static void seek_pulse(br_t *r, int dir, float mm)
{
    const float g = r->sk_g[dir < 0] > 0 ? r->sk_g[dir < 0] : SK_G0;
    const int ms = (int)clampf(roundf(mm / g), SK_PULSE_MIN, SK_PULSE_MAX);
    r->sk_dir = (int8_t)dir;
    r->sk_preq = r->sk_pms = ms;
    r->sk_px0 = r->x_shaft;
    r->x_target = r->x_shaft;
    r->sk_phase = SK_PULSE;
}

/* What the last move taught: stiffness (from the previous point) and, after a pulse, the
 * cord per ms of pulse. */
static void seek_learn(br_t *r, float x, float y)
{
    const float tol = seek_tol(r), dx = x - r->sk_xp, dy = y - r->sk_yp;
    const bool fine = fabsf(dx) >= SK_MIN_DX_FINE && fabsf(dy) >= 0.5f * tol;
    if ((fabsf(dx) >= SK_MIN_DX && fabsf(dy) >= tol) || fine) {
        if (dy / dx > 0) {
            r->sk_k = dy / dx;
            r->sk_kmode = r->mode;
        }
    } else if (fabsf(dx) >= SK_LOST_DX && fabsf(dy) < 0.25f * tol) {
        r->sk_k = 0;                            /* no contact (any more) */
    }                                           /* else (a small move, within the pulse): keep it */
    if (r->sk_pms > 0) {
        float *g = &r->sk_g[r->sk_dir < 0];
        const float moved = r->sk_dir * (x - r->sk_px0);
        if (moved >= SK_PULSE_SEEN) {
            const float gm = moved / (float)r->sk_pms;
            *g = *g > 0 ? 0.5f * (*g + gm) : gm;
        } else {
            *g = (*g > 0 ? *g : SK_G0) * 0.6f;  /* static friction: longer next time */
        }
        *g = clampf(*g, 0.0002f, 0.05f);
        if (r->sk_k <= 0) {
            r->sk_probe = fminf(r->sk_probe * 2.0f, SK_FINE_MM);   /* too small to tell: bigger */
        }
    }
    r->sk_pms = 0;
    r->sk_xp = x;
    r->sk_yp = y;
}

/* Settled at value y: learn, then the next step (or hold). track: a correction while
 * holding (one small pulse, then hold again). */
static void seek_step(br_t *r, const cal_data_t *c, float y, bool track)
{
    seek_learn(r, r->x_shaft, y);
    if (r->sk_track) {
        seek_hold(r, y);                        /* the correction is done: the hold judges it */
        return;
    }
    const float x = r->x_shaft, tgt = seek_target(r), e = tgt - y;
    const int dir = seek_dir(r, c, e);
    if (!dir || ++r->sk_n > SK_MAX_STEPS) {
        seek_hold(r, y);
        return;
    }
    r->sk_track = track;
    if (r->sk_k <= 0) {
        /* far (nothing under the head yet, or most of the way to go): approach; in contact
         * and close: a small pulse to measure the stiffness */
        if (!track && fabsf(e) > 0.5f * fmaxf(fabsf(tgt), fabsf(y))) {
            seek_approach(r, c, y);
        } else {
            seek_pulse(r, dir, r->sk_probe);
        }
        return;
    }
    /* pressing: sgain of the way (the tissue stiffens, never overshoot); releasing: all of
     * it (ending a little low does no harm) */
    float want = (dir > 0 ? s_cfg.sgain : 1.0f) * e / r->sk_k;
    if (track) {
        const float cap = fminf(s_cfg.hstep * fabsf(tgt) / r->sk_k, SK_FINE_MM);
        want = clampf(want, -cap, cap);
    }
    if (fabsf(want) < SK_FINE_MM) {
        seek_pulse(r, dir, fabsf(want));
        return;
    }
    r->sk_dir = (int8_t)dir;
    r->x_target = clampf(x + clampf(want, -s_cfg.sstep, s_cfg.sstep), 0.0f, x_bottom(c));
    r->sk_stopped = false;
    r->sk_t = r->sk_mt = 0;
    r->sk_ckx = x;
    r->sk_phase = SK_MOVE;
    pos_reset(r);
}

/* Brake here (the position loop holds the cord where it is now), then settle. */
static void seek_stop(br_t *r)
{
    r->x_target = r->x_shaft;
    r->sk_stopped = true;
    r->sk_t = 0;
    r->sk_phase = SK_MOVE;
    pos_reset(r);
}

/* A press / force move under way (not stopping, not settling, not holding). */
static bool seek_moving(const br_t *r)
{
    return (r->mode == CTRL_PRESS || r->mode == CTRL_FORCE) && !r->sk_stopped &&
           (r->sk_phase == SK_APPROACH || r->sk_phase == SK_MOVE);
}

/* Winding at full duty and the cord does not follow (blocked, or more force than the motor
 * has): hold where it is, flag it, no new steps until a new command. Does not rely on the
 * stall guard, whose window a noisy shaft angle can keep resetting. */
static bool seek_blocked(br_t *r)
{
    /* winding only: a release may wait for the arm (the return magnets, a finger on it) */
    if (++r->sk_mt % (int)(SK_PROG_S / DT) || r->sk_dir < 0) {
        return false;
    }
    if (fabsf(r->x_shaft - r->sk_ckx) >= SK_MIN_DX) {
        r->sk_ckx = r->x_shaft;
        return false;
    }
    r->fault |= CF_STALL;
    r->sk_stuck = true;
    r->x_target = r->x_shaft;
    pos_reset(r);
    seek_hold(r, seek_value(r, false));
    return true;
}

/* One slot: sets x_target for the position loop (or asks control() for a pulse). */
static void seek_slot(br_t *r, const cal_data_t *c)
{
    const float tgt = seek_target(r), yf = seek_value(r, true);
    /* pulse ripple: the fast value around a settled one (settling: the mean so far, after
     * the first part; holding: the average), decaying peak */
    r->sk_rip *= 1.0f - DT / SK_RIP_S;
    if (r->sk_phase == SK_HOLD) {
        r->sk_rip = fmaxf(r->sk_rip, fabsf(yf - r->sk_avg));
    } else if (r->sk_phase == SK_MOVE && r->pos_held && r->sk_cnt >= 20) {
        r->sk_rip = fmaxf(r->sk_rip, fabsf(yf - r->sk_sum / (float)r->sk_cnt));
    }
    switch (r->sk_phase) {
    case SK_START:
        r->sk_n = 0;
        seek_approach(r, c, seek_value(r, false));
        break;
    case SK_APPROACH: {
        const float e0 = r->sk_dir * (tgt - r->sk_y0), seen = r->sk_dir * (yf - r->sk_y0);
        if (!r->sk_contact && seen >= SK_CONTACT * e0) {
            r->sk_contact = true;
            r->sk_xp = r->x_shaft;
            r->sk_yp = yf;
        }
        /* or at the end of the stroke (bottom: above the stop; nothing under the head, the
         * step after settling flags it) */
        if ((seen >= s_cfg.sfrac * e0 && fabsf(r->x_shaft - r->sk_x0) >= SK_APPR_MIN) || seek_passed(r, yf) ||
            r->sk_dir * (r->x_target - r->x_shaft) <= s_cfg.deadband) {
            seek_stop(r);
        } else {
            seek_blocked(r);
        }
        break;
    }
    case SK_PULSE:
        if (!r->sk_preq && --r->sk_pwait <= 0) {
            seek_stop(r);                       /* the driver has braked: settle */
        }
        break;
    case SK_MOVE:
        if (!r->sk_stopped && (seek_passed(r, yf) || r->sk_dir * (r->x_target - r->x_shaft) <= s_cfg.deadband)) {
            seek_stop(r);       /* arrived, or past the target value: brake, steps go on from here */
        } else if (!r->pos_held) {
            r->sk_t = 0;
            if (!r->sk_stopped && !seek_blocked(r) && r->sk_mt * DT > SK_MOVE_S) {
                seek_stop(r);
            }
        } else {
            const int skip = (int)(SK_SKIP_S / DT);
            if (r->sk_t == skip) {
                r->sk_sum = 0;
                r->sk_cnt = 0;
            }
            if (++r->sk_t > skip) {
                r->sk_sum += yf;
                r->sk_cnt++;
            }
            if (r->sk_t * DT >= s_cfg.settle) {
                seek_step(r, c, r->sk_cnt ? r->sk_sum / (float)r->sk_cnt : seek_value(r, false), false);
            }
        }
        break;
    case SK_HOLD:
        /* averaged over htau (the pulse, slow waves): still out of 1.5x the band (the tissue
         * relaxing, the wrist moving) after at least that long: one small correction */
        r->sk_avg += DT / (s_cfg.htau + DT) * (seek_value(r, false) - r->sk_avg);
        r->sk_bt = fabsf(tgt - seek_value(r, false)) > SK_LOST_TOL * seek_tol(r) ? r->sk_bt + 1 : 0;
        if (s_cfg.track > 0.5f && !r->sk_stuck && r->sk_bt * DT >= SK_HOLD_S) {
            r->sk_n = 0;
            seek_step(r, c, seek_value(r, false), false);
        } else if (r->sk_t * DT < fmaxf(SK_HOLD_S, s_cfg.htau)) {
            r->sk_t++;
        } else if (s_cfg.track > 0.5f && !r->sk_stuck && fabsf(tgt - r->sk_avg) > 1.5f * seek_tol(r)) {
            r->sk_n = 0;
            seek_step(r, c, r->sk_avg, true);
        }
        break;
    }
}

static void control(int b, br_t *r, const cal_data_t *c, bool mag_ok, action_t *act)
{
    const bool cal_ok = c->shaft_ok && c->plat_ok && r->have_xs && r->have_xp;
    float u = 0;
    act->act = false;

    if (r->mode == CTRL_PROBE) {                /* calibration: own end checks, no guards */
        probe_slot(r, mag_ok, act);
        return;
    }

    if (r->mode == CTRL_FORCE && !r->have_f) {
        r->fault |= CF_NOCAL;
        r->mode = CTRL_IDLE;
        r->brake_req = true;
    }
    if (r->mode != CTRL_IDLE && !mag_ok) {
        r->fault |= CF_SENSOR;
        r->mode = CTRL_IDLE;
        r->brake_req = true;
    } else if (r->mode != CTRL_IDLE && !cal_ok) {
        r->fault |= CF_NOCAL;
        r->mode = CTRL_IDLE;
        r->brake_req = true;
    }

    if (s_guard && cal_ok) {
        float diff = r->x_plat - r->x_shaft;            /* > 0 slack, < 0 breakaway */
        if (mode_driving(r->mode)) {
            r->gap_ref = fminf(r->gap_ref, fmaxf(diff, 0.0f));   /* the offset fades away from the ends */
        }
        if (-diff > s_cfg.brk) {
            r->fault |= CF_BREAKAWAY;     /* reported in telemetry (no logging in a critical section) */
            /* Whatever the branch was doing (a manual jog too): give the cord back until the arm
             * and the cord agree. Releasing only lowers the force on the wrist. A run that gave
             * up leaves the fault latched and the branch idle until "clear". */
            if (r->mode != CTRL_UNWIND && !(r->mode == CTRL_IDLE && r->unwind_hold)) {
                unwind_begin(r, -diff + UNWIND_EXTRA_MM, s_cfg.dmax);
            }
        } else if (diff > r->gap_ref + s_cfg.slack) {
            r->fault |= CF_SLACK;
            /* Only a branch that is actively driving re-tensions. An idle branch never
             * moves by itself: it only reports the fault. */
            if (mode_driving(r->mode)) {
                retension_begin(r, r->mode, 2.0f * s_cfg.slack + 0.5f, s_cfg.dmax);
            }
        }
    }

    bool over = (r->p0_ok && r->p_dc > s_cfg.pmax) || (r->have_f && r->f_est > s_cfg.fmax);
    if (over && r->mode != CTRL_RELIEF && r->mode != CTRL_UNWIND) {   /* unwinding releases too */
        r->fault |= CF_OVERPRESS;
        if (cal_ok && r->x_shaft > 0) {     /* at the top there is nothing left to release */
            r->prev_mode = r->mode;
            r->mode = CTRL_RELIEF;
        } else {
            r->mode = CTRL_IDLE;
            r->brake_req = true;
        }
    }

    if (s_wdt_ms && mode_driving(r->mode) &&
        (esp_timer_get_time() - s_last_ping) > (int64_t)s_wdt_ms * 1000) {
        r->fault |= CF_WDT;
        r->mode = CTRL_POS;                           /* host gone: go back to the top */
        r->x_target = 0;
    }

    switch (r->mode) {
    case CTRL_PROBE:                            /* handled above */
    case CTRL_IDLE:
        r->u = 0;
        if (r->brake_req) {
            r->brake_req = false;
            act->act = true;
            act->brake = true;
        }
        return;
    case CTRL_RETENSION:
        /* friction: more duty while the shaft does not turn, then keep what got it moving */
        if (r->hist_n >= HIST_N && fabsf(r->unw - r->hist[r->hist_i]) < s_cfg.stall_deg) {
            r->rt_boost += RT_BOOST;
        }
        u = fminf(s_cfg.retension + r->rt_boost, fmaxf(r->rt_dmax, s_cfg.retension));
        r->rt_boost = u - s_cfg.retension;
        if (r->x_shaft - r->rt_x0 > r->rt_max) {
            /* Wound well past the measured slack and still not taut: the estimate is
             * off (calibration), not the cord. Stop instead of winding to the limit. */
            r->mode = CTRL_IDLE;
            r->u = 0;
            act->act = true;
            act->brake = true;
            return;
        }
        if (r->x_plat - r->x_shaft < r->gap_ref + s_cfg.slack * 0.5f) {
            ctrl_mode_t back = r->prev_mode;
            r->mode = mode_driving(back) ? back : CTRL_IDLE;     /* same target as before */
            pos_reset(r);
            r->brake_req = false;
            u = 0;
            if (r->mode == CTRL_IDLE) {     /* ctrl_rewind done */
                r->fault &= (uint8_t)~(CF_SLACK | CF_STALL);
                r->u = 0;
                act->act = true;
                act->brake = true;
                return;
            }
        }
        break;
    case CTRL_UNWIND:
        if (r->x_shaft - r->x_plat < s_cfg.slack * 0.5f) {
            /* cord and arm agree again: the protection platform is back on its magnets */
            r->fault &= (uint8_t)~(CF_BREAKAWAY | CF_STALL | CF_SLACK);
            r->mode = CTRL_IDLE;
            r->u = 0;
            act->act = true;
            act->brake = true;
            return;
        }
        {
            /* The arm may still be moving away (a fast push keeps going after the guard
             * tripped): the budget follows the largest mismatch seen, not the first one. */
            const float mis = r->x_shaft - r->x_plat;
            r->rt_max = fmaxf(r->rt_max, mis + UNWIND_EXTRA_MM);
        }
        if (r->rt_x0 - r->x_shaft > r->rt_max || r->x_shaft < -MANUAL_SLACK_MM) {
            /* released more than the arm was ever away and it still does not follow (still
             * held up, or the estimate is off): stop before the cord goes loose and tangles */
            r->unwind_hold = true;
            r->mode = CTRL_IDLE;
            r->u = 0;
            act->act = true;
            act->brake = true;
            return;
        }
        if (r->hist_n >= HIST_N && fabsf(r->unw - r->hist[r->hist_i]) < s_cfg.stall_deg) {
            r->rt_boost += RT_BOOST;            /* friction: more duty while the shaft does not turn */
        }
        {
            /* as fast as a position move while far away (the magnet keeps the cord taut),
             * slowing down near the arm; the boost only ever adds friction duty */
            const float base = clampf(s_cfg.kp * (r->x_shaft - r->x_plat) + s_cfg.dmin, s_cfg.relief,
                                      fmaxf(s_cfg.dmax, s_cfg.relief));
            u = -fminf(base + r->rt_boost, fmaxf(r->rt_dmax, base));
            r->rt_boost = -u - base;
        }
        break;
    case CTRL_RELIEF:
        u = -s_cfg.relief;
        /* never past the top: still pressed there (e.g. by a finger), it would only unwind the cord */
        if (r->x_shaft <= 0 ||
            (r->p_dc < 0.85f * s_cfg.pmax && (!r->have_f || r->f_est < 0.85f * s_cfg.fmax))) {
            r->mode = CTRL_IDLE;
            r->u = 0;
            act->act = true;
            act->brake = true;
            return;
        }
        break;
    case CTRL_FORCE:
    case CTRL_PRESS:
        seek_slot(r, c);
        if (r->sk_phase == SK_PULSE) {
            /* a fine move: one timed pulse at full duty, the driver brakes after it; the
             * slots until then leave the motor alone */
            if (r->sk_preq) {
                act->act = true;
                act->brake = false;
                act->duty = (float)c->sign * r->sk_dir * s_cfg.dmax;
                act->pulse_ms = (uint16_t)r->sk_preq;
                r->sk_pwait = r->sk_preq * 1000 / SENSE_SLOT_US + 2;
                r->sk_preq = 0;
            }
            r->u = 0;
            r->stall_cnt = 0;
            return;
        }
        __attribute__((fallthrough));
    case CTRL_WAVE:
        if (r->mode == CTRL_WAVE) {
            r->x_target = wave_target(b, r, c);
        }
        __attribute__((fallthrough));
    case CTRL_POS: {
        /* P + dmin alone stops a few hundredths short under load (friction and the load
         * grow, the P term shrinks) and would sit there powered. So: while the shaft is
         * stuck short of the target, add friction duty (only then: a plain integrator
         * winds up during the static friction and overshoots once the shaft breaks free);
         * keep it while moving; brake inside the deadband and stay braked until the error
         * leaves twice the deadband (no twitching at its edge). */
        float e = r->x_target - r->x_shaft;
        const float ae = fabsf(e);
        if (ae < s_cfg.deadband || (r->pos_held && ae < 2.0f * s_cfg.deadband)) {
            u = 0;
            r->pos_held = true;
            r->pos_boost = 0;
        } else {
            const int8_t dir = e > 0 ? 1 : -1;
            if (dir != r->pos_dir) {            /* overshoot or new direction: friction starts afresh */
                r->pos_boost = 0;
                r->pos_dir = dir;
            }
            r->pos_held = false;
            /* press / force moves: full duty (the P term of a step of tenths of a mm, against
             * friction that grows with the load, crawls without ever counting as stuck); they
             * brake as soon as they arrive (seek_slot) */
            const float base = seek_moving(r) ? s_cfg.dmax : fminf(s_cfg.kp * ae + s_cfg.dmin, s_cfg.dmax);
            /* boost only once the slew has delivered the duty asked for, and the shaft still does not turn */
            if (fabsf(r->u) >= base + r->pos_boost - 0.005f && shaft_stuck(r)) {
                r->pos_boost += RT_BOOST;
            }
            r->pos_boost = fminf(r->pos_boost, s_cfg.dmax - base);    /* base grows with the error too */
            u = (float)dir * (base + r->pos_boost);
        }
        /* Releasing: the return magnets lift the arm slower than the motor unwinds. Wait for
         * the arm instead of letting the cord go loose (it slips off the spool). */
        if (u < 0 && s_guard && r->x_plat - r->x_shaft > r->gap_ref + s_cfg.slack * 0.5f) {
            u = 0;
            r->pos_boost = 0;                   /* waiting, not stuck */
        }
        break;
    }
    }

    /* stroke limits: the gearbox is strong enough to keep winding (and stretching the
     * cord) after the platform has reached its bottom, so check both positions */
    if (u > 0 && (r->x_shaft > c->travel_mm + LIMIT_MM || r->x_plat > c->travel_mm + LIMIT_MM)) {
        u = 0;
        r->fault |= CF_RANGE;
    }

    /* stall: duty applied but the shaft does not turn. Modes that add friction duty while
     * stuck (position family, re-tension, unwind) stall only once that duty is at its cap. */
    const bool rt = r->mode == CTRL_RETENSION || r->mode == CTRL_UNWIND;
    const float rt_cap = fmaxf(r->rt_dmax, r->mode == CTRL_UNWIND ? s_cfg.relief : s_cfg.retension);
    const float stall_at = rt ? rt_cap - 0.01f : mode_driving(r->mode) ? s_cfg.dmax - 0.01f : s_cfg.stall_duty;
    if (fabsf(r->u) >= stall_at && r->hist_n >= HIST_N) {
        r->stall_cnt = shaft_stuck(r) ? r->stall_cnt + 1 : 0;
        if (r->stall_cnt * SENSE_SLOT_US / 1000 >= (int)s_cfg.stall_ms) {
            r->fault |= CF_STALL;
            r->cool_cnt = 60;            /* 300 ms */
            r->stall_cnt = 0;
            r->pos_boost = 0;            /* the retry builds the friction duty up again */
            if (r->mode == CTRL_PRESS || r->mode == CTRL_FORCE) {
                /* can't go further (the motor's limit, or blocked): hold where it is, no
                 * new steps until a new command; the target does not run away */
                r->x_target = r->x_shaft;
                r->sk_stuck = true;
                seek_hold(r, seek_value(r, false));
            }
            if (rt) {                    /* can't turn it: give up instead of retrying for ever */
                r->unwind_hold |= r->mode == CTRL_UNWIND;
                r->mode = CTRL_IDLE;
                r->cool_cnt = 0;
                r->u = 0;
                act->act = true;
                act->brake = true;
                return;
            }
        }
    } else {
        r->stall_cnt = 0;
    }
    if (r->cool_cnt > 0) {
        r->cool_cnt--;
        u = 0;
    }

    /* slew limit (stopping is immediate) */
    if (u == 0) {
        r->u = 0;
    } else {
        r->u += clampf(u - r->u, -s_cfg.slew, s_cfg.slew);
    }
    act->act = true;
    act->brake = fabsf(r->u) < 0.02f;
    act->duty = (float)c->sign * r->u;
}

/* Manual drive (motor command, branch IDLE): with a platform calibration and the guard
 * on, the same stroke limits apply. Returns true if the motor must be braked. */
static bool manual_guard(br_t *r, const cal_data_t *c, float duty)
{
    if (!s_guard || !c->shaft_ok || !c->plat_ok || !r->have_xs || !r->have_xp) {
        return false;
    }
    if (duty * (float)c->sign > 0) {                    /* tension */
        if (r->x_shaft > c->travel_mm + LIMIT_MM || r->x_plat > c->travel_mm + LIMIT_MM) {
            r->fault |= CF_RANGE;
            return true;
        }
        if (r->x_shaft - r->x_plat > s_cfg.brk) {
            r->fault |= CF_BREAKAWAY;
            return true;
        }
    } else if (r->x_shaft < -MANUAL_SLACK_MM) {         /* release: no loose cord to tangle */
        r->fault |= CF_RANGE;
        return true;
    }
    return false;
}

void ctrl_on_slot(sense_sample_t *s)
{
    /* Sampling (re)started: the shaft may have moved meanwhile, so re-derive the turn
     * from the absolute angle (the stroke is shorter than one turn). */
    static int64_t s_prev_us;
    int64_t now = esp_timer_get_time();
    bool resync = now - s_prev_us > 4 * SENSE_SLOT_US;
    s_prev_us = now;

    portENTER_CRITICAL(&s_mux);
    s_wave_ph += s_wave_dph;
    if (s_wave_ph >= 1.0f) {
        s_wave_ph -= 1.0f;
    }
    s_wave_in = fminf(s_wave_in + s_wave_dph, 1.0f);
    portEXIT_CRITICAL(&s_mux);

    for (int b = 0; b < NUM_BRANCHES; b++) {
        br_t *r = &s_br[b];
        const cal_data_t *c = &s_cal[b];
        uint16_t lm = (1u << (b * 3 + SENSE_SHAFT_IDX)) | (1u << (b * 3 + SENSE_PLAT_IDX));
        bool mag_ok = !(s->m_nack & lm);
        action_t act = {0};

        portENTER_CRITICAL(&s_mux);
        if (resync) {
            r->est_init = false;
        }
        estimate(b, r, c, s, mag_ok);
        estimate_force(r, c);
        control(b, r, c, mag_ok, &act);
        s->x_shaft[b] = r->have_xs ? (int16_t)clampf(r->x_shaft * 100.0f, -32767, 32767) : INT16_MIN;
        s->x_plat[b] = r->have_xp ? (int16_t)clampf(r->x_plat * 100.0f, -32767, 32767) : INT16_MIN;
        s->force[b] = r->have_f ? (int16_t)clampf(r->f_est * 100.0f, -32767, 32767) : INT16_MIN;
        s->mode[b] = (uint8_t)r->mode;
        s->fault[b] = r->fault;
        portEXIT_CRITICAL(&s_mux);

        if (act.act && act.pulse_ms && motor_is_enabled()) {
            motor_jog(b, act.duty, act.pulse_ms);
            r->applied_valid = false;           /* whatever comes next is sent */
        } else if (act.act && motor_is_enabled()) {
            /* avoid re-sending identical commands every slot; but re-send if the motor is not
             * doing what was sent (e.g. the timer of a jog the control took over braked it) */
            float d = act.brake ? 0.0f : act.duty;
            float cur = 0;
            motor_state_t ms = motor_get_state(b, &cur);
            bool differs = act.brake ? ms != MOTOR_BRAKE
                                     : (ms != MOTOR_DRIVE ||
                                        fabsf(cur - clampf(d, -MOTOR_MAX_DUTY, MOTOR_MAX_DUTY)) > 0.004f);
            if (!r->applied_valid || fabsf(d - r->applied) > 0.004f || differs) {
                if (act.brake) {
                    motor_brake(b);
                } else {
                    motor_set_duty(b, act.duty);
                }
                r->applied = d;
                r->applied_valid = true;
            }
        }
        float md = 0;
        if (motor_get_state(b, &md) == MOTOR_DRIVE && !act.act) {
            portENTER_CRITICAL(&s_mux);
            bool stop = r->mode == CTRL_IDLE && manual_guard(r, c, md);
            s->fault[b] = r->fault;
            portEXIT_CRITICAL(&s_mux);
            if (stop) {
                motor_brake(b);
                md = 0;
            }
        }
        s->duty[b] = (int8_t)lroundf(md * 100.0f);
    }
}

/* ------------------------------------------------------------------ commands */

static esp_err_t set_mode(int b, ctrl_mode_t m, float target)
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_mux);
    br_t *r = &s_br[b];
    const cal_data_t *c = &s_cal[b];
    if (m == CTRL_IDLE) {
        r->unwind_hold |= r->mode == CTRL_UNWIND || (r->fault & CF_BREAKAWAY);  /* STOP wins */
        r->mode = CTRL_IDLE;
        r->brake_req = true;
        r->applied_valid = false;
    } else if (!(c->shaft_ok && c->plat_ok)) {
        err = ESP_ERR_INVALID_STATE;          /* no calibration */
    } else if (m == CTRL_FORCE && !r->have_f) {
        err = ESP_ERR_NOT_SUPPORTED;          /* no force calibration (or estimate unavailable) */
    } else if (r->fault & CF_BREAKAWAY) {
        err = ESP_ERR_NOT_ALLOWED;            /* clear first */
    } else if (m == CTRL_PRESS && !r->p0_ok) {
        err = ESP_ERR_NOT_FINISHED;           /* baseline not captured yet */
    } else {
        /* A new level while holding the last one, or the same mode again after a stop with
         * the cord where it was: the stiffness measured there is still good. Holding (braked,
         * settled, averaged): the steps start at once; else after settling. */
        const bool seek = m == CTRL_PRESS || m == CTRL_FORCE;
        const bool keep_k = seek && r->sk_k > 0 && r->sk_kmode == m && r->have_xs &&
                            fabsf(r->x_shaft - r->sk_xp) < SK_KEEP_DX;
        const bool keep = keep_k && m == r->mode && r->sk_phase == SK_HOLD && !r->sk_stuck && r->pos_held;
        if (m == CTRL_POS) {
            r->x_target = clampf(target, 0.0f, x_bottom(c));
        } else {
            if (m == CTRL_FORCE) {
                r->f_target = clampf(target, 0.0f, s_cfg.fmax * 0.95f);
            } else {
                r->p_target = clampf(target, 0.0f, s_cfg.pmax * 0.95f);
            }
            r->sk_stuck = false;
            r->sk_track = false;
            r->sk_n = 0;
            r->sk_pms = r->sk_preq = 0;
            r->sk_probe = SK_PROBE_MM;
            if (keep) {
                r->sk_phase = SK_MOVE;          /* "arrived and settled": the next slot steps */
                r->sk_stopped = true;
                r->sk_t = (int)(s_cfg.settle / DT);
                r->sk_sum = r->sk_avg;          /* on the value averaged while holding */
                r->sk_cnt = 1;
            } else if (keep_k) {
                r->x_target = clampf(r->x_shaft, 0.0f, x_bottom(c));    /* braked here, settle, step */
                r->sk_phase = SK_MOVE;
                r->sk_stopped = true;
                r->sk_t = 0;
                r->sk_xp = r->x_shaft;          /* the cord moved a little since: start from here */
            } else {
                r->x_target = r->have_xs ? clampf(r->x_shaft, 0.0f, x_bottom(c)) : 0.0f;
                r->sk_phase = SK_START;
                r->sk_k = 0;
                r->sk_rip = 0;
            }
        }
        r->gap_ref = r->have_xs && r->have_xp ? fmaxf(r->x_plat - r->x_shaft, 0.0f) : 0.0f;
        r->unwind_hold = false;
        if (!keep) {
            pos_reset(r);
        }
        r->mode = m;
        r->applied_valid = false;
    }
    portEXIT_CRITICAL(&s_mux);
    s_last_ping = esp_timer_get_time();
    return err;
}

esp_err_t ctrl_idle(int b) { return set_mode(b, CTRL_IDLE, 0); }
esp_err_t ctrl_pos(int b, float mm) { return set_mode(b, CTRL_POS, mm); }
esp_err_t ctrl_press(int b, float hpa) { return set_mode(b, CTRL_PRESS, hpa); }
esp_err_t ctrl_force(int b, float n) { return set_mode(b, CTRL_FORCE, n); }

esp_err_t ctrl_wave(float stroke_mm, float period_s)
{
    if (!(stroke_mm >= 0.2f && stroke_mm <= 20.0f && period_s >= 2.0f && period_s <= 60.0f)) {
        return ESP_ERR_INVALID_ARG;             /* NaN too */
    }
    esp_err_t err = ESP_ERR_INVALID_STATE;      /* nothing calibrated */
    portENTER_CRITICAL(&s_mux);
    for (int b = 0; b < NUM_BRANCHES; b++) {
        if (s_cal[b].shaft_ok && s_cal[b].plat_ok) {
            if (s_br[b].fault & CF_BREAKAWAY) {
                err = ESP_ERR_NOT_ALLOWED;      /* clear first */
                break;
            }
            err = ESP_OK;
        }
    }
    if (err == ESP_OK) {
        s_wave_mm = stroke_mm;
        s_wave_dph = DT / period_s;
        s_wave_ph = s_wave_in = 0;
        for (int b = 0; b < NUM_BRANCHES; b++) {
            br_t *r = &s_br[b];
            if (s_cal[b].shaft_ok && s_cal[b].plat_ok) {
                r->wv_x0 = r->have_xs ? clampf(r->x_shaft, 0.0f, x_bottom(&s_cal[b])) : 0.0f;
                r->x_target = r->wv_x0;
                r->gap_ref = r->have_xs && r->have_xp ? fmaxf(r->x_plat - r->x_shaft, 0.0f) : 0.0f;
                r->unwind_hold = false;
                pos_reset(r);
                r->mode = CTRL_WAVE;
                r->applied_valid = false;
            }
        }
    }
    portEXIT_CRITICAL(&s_mux);
    s_last_ping = esp_timer_get_time();
    return err;
}

void ctrl_clear(int b)
{
    if (b >= 0 && b < NUM_BRANCHES) {
        portENTER_CRITICAL(&s_mux);
        s_br[b].fault = 0;
        s_br[b].unwind_hold = false;        /* a breakaway still there unwinds again */
        portEXIT_CRITICAL(&s_mux);
    }
}

esp_err_t ctrl_rewind(int b)
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_mux);
    br_t *r = &s_br[b];
    float loose = r->x_plat - r->x_shaft;       /* > 0 loose cord, < 0 arm behind the cord */
    if (!s_cal[b].shaft_ok || !s_cal[b].plat_ok || !r->have_xs || !r->have_xp) {
        err = ESP_ERR_INVALID_STATE;
    } else if (fabsf(loose) < s_cfg.slack * 0.5f) {
        err = ESP_ERR_NOT_FOUND;
    } else {
        r->fault = 0;
        r->unwind_hold = false;
        r->stall_cnt = r->cool_cnt = 0;
        r->u = 0;
        r->applied_valid = false;
        r->gap_ref = 0;
        if (loose > 0) {
            retension_begin(r, CTRL_IDLE, loose + 0.5f, REWIND_DMAX);
        } else {
            unwind_begin(r, -loose + UNWIND_EXTRA_MM, REWIND_DMAX);
        }
    }
    portEXIT_CRITICAL(&s_mux);
    s_last_ping = esp_timer_get_time();
    return err;
}

esp_err_t ctrl_probe(int b, float duty, uint32_t max_ms, float max_deg, float b_thr_mT, probe_until_t until)
{
    if (b < 0 || b >= NUM_BRANCHES || isnan(duty) || fabsf(duty) > MOTOR_MAX_DUTY || max_deg <= 0 ||
        b_thr_mT < 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_cal[b].shaft_ok) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!sense_running()) {
        return ESP_ERR_NOT_FINISHED;
    }
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_mux);
    br_t *r = &s_br[b];
    if (!r->est_init) {
        err = ESP_ERR_NOT_FINISHED;
    } else {
        r->pr_duty = duty;
        r->pr_max_deg = max_deg;
        r->pr_bthr = b_thr_mT;
        r->pr_until = until;
        r->pr_max_slots = (int)(max_ms * 1000u / SENSE_SLOT_US);
        r->pr_unw0 = r->unw;
        r->pr_bmag0 = sqrtf(r->bp[0] * r->bp[0] + r->bp[1] * r->bp[1] + r->bp[2] * r->bp[2]);
        r->pr_deg = 0;
        r->pr_slots = 0;
        r->pr_i = 0;
        r->pr_end = PROBE_NONE;
        if (until == PROBE_UNTIL_MOVE) {
            r->pr_k = 0;                        /* a new sweep starts with a take-up */
        }
        r->mode = CTRL_PROBE;
        r->applied_valid = false;
    }
    portEXIT_CRITICAL(&s_mux);
    return err;
}

const char *ctrl_probe_end_name(probe_end_t e)
{
    static const char *n[] = {"none", "still", "moved", "stall", "angle", "timeout", "abort", "rise"};
    return (unsigned)e < sizeof(n) / sizeof(n[0]) ? n[e] : "?";
}

void ctrl_release_branch(int b)
{
    if (b >= 0 && b < NUM_BRANCHES) {
        portENTER_CRITICAL(&s_mux);
        if (s_br[b].mode == CTRL_PROBE) {
            s_br[b].pr_end = PROBE_ABORT;
        }
        s_br[b].unwind_hold |= s_br[b].mode == CTRL_UNWIND || (s_br[b].fault & CF_BREAKAWAY);
        s_br[b].mode = CTRL_IDLE;
        s_br[b].u = 0;
        s_br[b].applied_valid = false;
        portEXIT_CRITICAL(&s_mux);
    }
}

void ctrl_all_idle(void)
{
    for (int b = 0; b < NUM_BRANCHES; b++) {
        ctrl_release_branch(b);
    }
}

void ctrl_stop_all(void)
{
    ctrl_all_idle();
    for (int b = 0; b < NUM_BRANCHES; b++) {
        motor_brake(b);                     /* ESP_ERR_INVALID_STATE with the rail off: fine */
    }
}

bool ctrl_manual_needs_sampling(int b)
{
    return b >= 0 && b < NUM_BRANCHES && s_guard && s_cal[b].shaft_ok && s_cal[b].plat_ok;
}

uint8_t ctrl_park_begin(void)
{
    uint8_t mask = 0;
    for (int b = 0; b < NUM_BRANCHES; b++) {
        if (s_cal[b].shaft_ok && s_cal[b].plat_ok) {
            portENTER_CRITICAL(&s_mux);
            s_br[b].fault &= (uint8_t)~(CF_STALL | CF_RANGE | CF_SLACK);
            portEXIT_CRITICAL(&s_mux);
            if (ctrl_pos(b, 0.0f) == ESP_OK) {
                mask |= (uint8_t)(1u << b);
            }
        }
    }
    return mask;
}

uint8_t ctrl_park_pending(uint8_t mask)
{
    uint8_t left = 0;
    portENTER_CRITICAL(&s_mux);
    for (int b = 0; b < NUM_BRANCHES; b++) {
        const br_t *r = &s_br[b];
        if ((mask & (1u << b)) && r->mode != CTRL_IDLE &&
            !(r->have_xs && fabsf(r->x_shaft) < PARK_TOL_MM)) {
            left |= (uint8_t)(1u << b);
        }
    }
    portEXIT_CRITICAL(&s_mux);
    return left;
}

void ctrl_link_lost(void)
{
    for (int b = 0; b < NUM_BRANCHES; b++) {
        ctrl_mode_t m = s_br[b].mode;
        /* RETENSION too: it would resume the previous target when done */
        if (mode_driving(m) || m == CTRL_RETENSION) {
            ctrl_pos(b, 0.0f);
        }
    }
}

void ctrl_zero(void)
{
    portENTER_CRITICAL(&s_mux);
    for (int b = 0; b < NUM_BRANCHES; b++) {
        s_br[b].p0_ok = false;
        s_br[b].p0_acc = 0;
        s_br[b].p0_n = 0;
    }
    portEXIT_CRITICAL(&s_mux);
}

void ctrl_guard(bool on) { s_guard = on; }
bool ctrl_guard_enabled(void) { return s_guard; }
void ctrl_set_wdt(uint32_t ms) { s_wdt_ms = ms; s_last_ping = esp_timer_get_time(); }
uint32_t ctrl_get_wdt(void) { return s_wdt_ms; }
void ctrl_ping(void) { s_last_ping = esp_timer_get_time(); }

void ctrl_get_status(int b, ctrl_status_t *st)
{
    memset(st, 0, sizeof(*st));
    if (b < 0 || b >= NUM_BRANCHES) {
        return;
    }
    portENTER_CRITICAL(&s_mux);
    const br_t *r = &s_br[b];
    st->mode = r->mode;
    st->fault = r->fault;
    st->cal_shaft = s_cal[b].shaft_ok;
    st->cal_plat = s_cal[b].plat_ok;
    st->have_xs = r->have_xs;
    st->have_xp = r->have_xp;
    st->x_shaft = r->x_shaft;
    st->x_plat = r->x_plat;
    st->x_target = r->x_target;
    st->p_dc = r->p_dc;
    st->p_target = r->p_target;
    st->p0 = r->p0;
    st->p0_ok = r->p0_ok;
    st->travel_mm = s_cal[b].travel_mm;
    st->cal_force = s_cal[b].force_ok;
    st->have_f = r->have_f;
    st->f_est = r->f_est;
    st->f_target = r->f_target;
    st->probe_end = r->mode == CTRL_PROBE ? PROBE_NONE : r->pr_end;
    st->probe_deg = r->pr_deg;
    portEXIT_CRITICAL(&s_mux);
    motor_get_state(b, &st->duty);
}

const char *ctrl_mode_name(ctrl_mode_t m)
{
    static const char *n[] = {"idle", "pos", "press", "retension", "relief", "force", "probe", "wave", "unwind"};
    return (unsigned)m < sizeof(n) / sizeof(n[0]) ? n[m] : "?";
}

esp_err_t ctrl_param_set(const char *name, float v)
{
    for (size_t i = 0; i < sizeof(s_params) / sizeof(s_params[0]); i++) {
        if (!strcasecmp(name, s_params[i].name)) {
            if (v < s_params[i].lo || v > s_params[i].hi) {
                return ESP_ERR_INVALID_SIZE;
            }
            *s_params[i].v = v;
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

int ctrl_params_format(char *buf, size_t n)
{
    int w = 0;
    for (size_t i = 0; i < sizeof(s_params) / sizeof(s_params[0]) && (size_t)w < n; i++) {
        w += snprintf(buf + w, n - w, "%s%s=%g", i ? " " : "", s_params[i].name, (double)*s_params[i].v);
    }
    return w;
}

/* ------------------------------------------------------------------ calibration */

static void cal_save(int b)
{
    nvs_handle_t h;
    if (nvs_open("cal", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "nvs open failed");
        return;
    }
    cal_blob_t blob = {.magic = CAL_MAGIC, .size = sizeof(cal_data_t), .d = s_cal[b]};
    char key[8];
    snprintf(key, sizeof(key), "br%c", 'A' + b);
    esp_err_t err = nvs_set_blob(h, key, &blob, sizeof(blob));
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs save %s: %s", key, esp_err_to_name(err));
    }
}

static void cal_load(void)
{
    nvs_handle_t h;
    if (nvs_open("cal", NVS_READONLY, &h) != ESP_OK) {
        return;
    }
    for (int b = 0; b < NUM_BRANCHES; b++) {
        static cal_blob_t blob;
        size_t len = sizeof(blob);
        char key[8];
        snprintf(key, sizeof(key), "br%c", 'A' + b);
        if (nvs_get_blob(h, key, &blob, &len) == ESP_OK && len == sizeof(blob) &&
            blob.magic == CAL_MAGIC && blob.size == sizeof(cal_data_t)) {
            s_cal[b] = blob.d;
            ESP_LOGI(TAG, "%c: calibration loaded (shaft %d, platform %d)", 'A' + b,
                     s_cal[b].shaft_ok, s_cal[b].plat_ok);
        }
    }
    nvs_close(h);
}

/* Staging: the first upload command of a session copies the active set; each part
 * (shaft / platform / force) that is uploaded is validated on commit, the others are kept. */
static cal_data_t *stage(int b)
{
    if (!s_staging[b]) {
        s_stage[b] = s_cal[b];
        s_up_shaft[b] = s_up_plat[b] = s_up_force[b] = false;
        s_staging[b] = true;
    }
    return &s_stage[b];
}

esp_err_t ctrl_cal_shaft(int b, float xc, float zc, float a, float bb, float rot)
{
    if (b < 0 || b >= NUM_BRANCHES || a <= 0 || bb <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    cal_data_t *c = stage(b);
    c->xc = xc;
    c->zc = zc;
    c->a = a;
    c->b = bb;
    c->rot = rot;
    s_up_shaft[b] = true;
    memset(s_stage_lut[b], 0, sizeof(s_stage_lut[b]));
    return ESP_OK;
}

esp_err_t ctrl_cal_lut(int b, int start, const int16_t *v, int n)
{
    if (b < 0 || b >= NUM_BRANCHES || start < 0 || start + n > LUT_N || !s_up_shaft[b]) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < n; i++) {
        s_stage[b].lut[start + i] = v[i];
        s_stage_lut[b][(start + i) / 32] |= 1u << ((start + i) % 32);
    }
    return ESP_OK;
}

esp_err_t ctrl_cal_plat(int b, int sign, int asign, const float axis[3], const float center[3],
                        float top_deg, float travel_mm, int n)
{
    if (b < 0 || b >= NUM_BRANCHES || (sign != 1 && sign != -1) || (asign != 1 && asign != -1) || n < 2 ||
        n > TAB_MAX || travel_mm <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    cal_data_t *c = stage(b);
    c->sign = (int8_t)sign;
    c->asign = (int8_t)asign;
    memcpy(c->axis, axis, sizeof(c->axis));
    memcpy(c->center, center, sizeof(c->center));
    c->top_deg = top_deg;
    c->travel_mm = travel_mm;
    c->n = (uint8_t)n;
    s_up_plat[b] = true;
    s_stage_tab[b] = 0;
    return ESP_OK;
}

esp_err_t ctrl_cal_tab(int b, int start, const float *mm, const float *sig, int n)
{
    if (b < 0 || b >= NUM_BRANCHES || !s_up_plat[b] || start < 0 || start + n > s_stage[b].n) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < n; i++) {
        s_stage[b].tab_mm[start + i] = mm[i];
        s_stage[b].tab_sig[start + i] = sig[i];
        s_stage_tab[b] |= 1ull << (start + i);
    }
    return ESP_OK;
}

esp_err_t ctrl_cal_force(int b, int np)
{
    if (b < 0 || b >= NUM_BRANCHES || np < 2 || np > FT_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    cal_data_t *c = stage(b);
    c->f_src = 0;
    c->fp_n = (uint8_t)np;
    c->fs_n = 0;
    memset(c->fs_x, 0, sizeof(c->fs_x));
    memset(c->fs_N, 0, sizeof(c->fs_N));
    s_up_force[b] = true;
    s_stage_fp[b] = 0;
    return ESP_OK;
}

esp_err_t ctrl_cal_force_off(int b)
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    s_cal[b].force_ok = 0;              /* e.g. before a new force calibration */
    if (s_br[b].mode == CTRL_FORCE) {
        s_br[b].mode = CTRL_IDLE;
        s_br[b].brake_req = true;
    }
    portEXIT_CRITICAL(&s_mux);
    cal_save(b);
    return ESP_OK;
}

esp_err_t ctrl_cal_ftab(int b, int start, const float *x, const float *f, int n)
{
    if (b < 0 || b >= NUM_BRANCHES || !s_up_force[b]) {
        return ESP_ERR_INVALID_ARG;
    }
    cal_data_t *c = &s_stage[b];
    if (start < 0 || start + n > c->fp_n) {
        return ESP_ERR_INVALID_ARG;
    }
    for (int i = 0; i < n; i++) {
        c->fp_x[start + i] = x[i];
        c->fp_N[start + i] = f[i];
        s_stage_fp[b] |= 1u << (start + i);
    }
    return ESP_OK;
}

static bool increasing(const float *x, int n)
{
    for (int i = 1; i < n; i++) {
        if (!(x[i] > x[i - 1])) {
            return false;
        }
    }
    return n >= 2;
}

static uint32_t mask_n(int n) { return n >= 32 ? 0xFFFFFFFFu : ((1u << n) - 1u); }

esp_err_t ctrl_cal_commit(int b, char *why, size_t n)
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_staging[b]) {
        snprintf(why, n, "nothing uploaded");
        return ESP_ERR_INVALID_STATE;
    }
    cal_data_t *c = &s_stage[b];
    int w = 0;
    bool fail = false;
    if (s_up_shaft[b]) {
        bool lut_full = true;
        for (int i = 0; i < LUT_N / 32; i++) {
            lut_full &= s_stage_lut[b][i] == 0xFFFFFFFFu;
        }
        c->shaft_ok = lut_full;
        fail |= !lut_full;
        w += snprintf(why + w, n - w, "shaft:%s ", lut_full ? "ok" : "LUT_INCOMPLETE");
    }
    if (s_up_plat[b]) {
        bool full = s_stage_tab[b] == ((c->n == 64) ? ~0ull : ((1ull << c->n) - 1));
        bool mono = full && increasing(c->tab_sig, c->n);
        c->plat_ok = mono;
        fail |= !mono;
        w += snprintf(why + w, n - w, "platform:%s ", !full ? "TABLE_INCOMPLETE" : mono ? "ok" : "NOT_MONOTONIC");
    }
    if (s_up_force[b]) {
        bool full = s_stage_fp[b] == mask_n(c->fp_n);
        c->force_ok = full && increasing(c->fp_x, c->fp_n);
        fail |= !c->force_ok;
        w += snprintf(why + w, n - w, "force:%s ", c->force_ok ? "ok" : !full ? "TABLE_INCOMPLETE" : "NOT_MONOTONIC");
    }
    if (s_up_shaft[b] && !s_up_plat[b] && c->plat_ok) {
        c->plat_ok = 0;                        /* new shaft frame: the old platform table no longer matches */
        w += snprintf(why + w, n - w, "platform:INVALIDATED(re-run) ");
    }
    c->plat_ok = c->plat_ok && c->shaft_ok;    /* platform positions need the calibrated shaft frame */
    snprintf(why + w, n - w, "-> shaft=%d platform=%d force=%d", c->shaft_ok, c->plat_ok, c->force_ok);
    s_staging[b] = false;
    if (fail) {
        return ESP_ERR_INVALID_STATE;          /* nothing changes on the device */
    }
    portENTER_CRITICAL(&s_mux);
    s_cal[b] = *c;
    s_br[b].est_init = false;
    s_br[b].mode = CTRL_IDLE;
    portEXIT_CRITICAL(&s_mux);
    cal_save(b);
    return ESP_OK;
}

esp_err_t ctrl_cal_clear(int b)
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    portENTER_CRITICAL(&s_mux);
    memset(&s_cal[b], 0, sizeof(s_cal[b]));
    s_br[b].est_init = false;
    s_br[b].mode = CTRL_IDLE;
    portEXIT_CRITICAL(&s_mux);
    s_staging[b] = false;
    cal_save(b);
    return ESP_OK;
}

_Static_assert(CTRL_SHAFT_LUT_N == LUT_N, "ctrl.h LUT size");

esp_err_t ctrl_cal_shaft_get(int b, float e[5], int16_t lut[CTRL_SHAFT_LUT_N])
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = ESP_OK;
    portENTER_CRITICAL(&s_mux);                 /* one consistent copy (a commit may replace it) */
    const cal_data_t *c = &s_cal[b];
    if (!c->shaft_ok) {
        err = ESP_ERR_NOT_FOUND;
    } else {
        e[0] = c->xc;
        e[1] = c->zc;
        e[2] = c->a;
        e[3] = c->b;
        e[4] = c->rot;
        memcpy(lut, c->lut, sizeof(c->lut));
    }
    portEXIT_CRITICAL(&s_mux);
    return err;
}

int ctrl_cal_format(int b, char *buf, size_t n)
{
    if (b < 0 || b >= NUM_BRANCHES) {
        return snprintf(buf, n, "bad branch");
    }
    const cal_data_t *c = &s_cal[b];
    return snprintf(buf, n, "shaft=%d xc=%.3f zc=%.3f a=%.3f b=%.3f rot=%.4f platform=%d sign=%d asign=%d "
                            "top_deg=%.2f travel_mm=%.3f n=%d force=%d fp_n=%d fp_max=%.2fN@%.1fhPa",
                    c->shaft_ok, c->xc, c->zc, c->a, c->b, c->rot, c->plat_ok, c->sign, (int)ang_sign(c),
                    c->top_deg,
                    c->travel_mm, c->n, c->force_ok, c->fp_n,
                    c->fp_n ? c->fp_N[c->fp_n - 1] : 0, c->fp_n ? c->fp_x[c->fp_n - 1] : 0);
}

esp_err_t ctrl_init(void)
{
    cal_load();
    s_last_ping = esp_timer_get_time();
    sense_set_slot_cb(ctrl_on_slot);
    return ESP_OK;
}
