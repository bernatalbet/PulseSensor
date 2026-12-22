/*
 * Host test: the real firmware control layer (main/ctrl.c) in closed loop with a
 * plant model, loaded with a calibration produced by the real Python pipeline
 * (tests/gen_cal_cmds.py -> cal_A.txt, same commands the GUI uploads).
 *
 * Plant (branch A): motor + 531:1 gearbox (speed drops with cord force), spool r = 2 mm,
 * stretchy cord, return magnet, optional skin (spring), bottom stop, "held down" and
 * "breakaway lift" disturbances. Sensors use the same models as tests/sim_device.py.
 *
 * Build/run: see run_ctrl_sim.sh
 */
#include "../../../main/ctrl.c"

#include <stdlib.h>

int64_t g_now_us;
static double g_finger;         /* extra pressure on the sensors, hPa */
static int g_jam;               /* the motor does not turn */
static double g_xp_off;         /* arm sensor offset, mm (seen near the bottom on B: +0.3) */
static int32_t g_zero;          /* stored pressure zero, LSB */
static double g_pulse = 2.0;    /* pulse amplitude, hPa */
static double g_pulse_rel;      /* ... plus this fraction of the skin pressure (the pulse grows with it) */

/* ---------------------------------------------------------------- stubs */
static float g_duty[3];
static int g_brake[3];
static int64_t g_jog_until[3];  /* motor_jog: brake at this time */
static int g_jogs;              /* pulses sent on branch A */
esp_err_t motor_set_duty(int m, float d) { g_duty[m] = d; g_brake[m] = 0; g_jog_until[m] = 0; return ESP_OK; }
esp_err_t motor_brake(int m) { g_duty[m] = 0; g_brake[m] = 1; g_jog_until[m] = 0; return ESP_OK; }
esp_err_t motor_jog(int m, float d, uint32_t ms)
{
    g_duty[m] = d;
    g_brake[m] = 0;
    g_jog_until[m] = g_now_us + (int64_t)ms * 1000;
    g_jogs += m == 0;
    return ESP_OK;
}
bool motor_is_enabled(void) { return true; }
motor_state_t motor_get_state(int m, float *d) { if (d) *d = g_duty[m]; return g_brake[m] ? MOTOR_BRAKE : MOTOR_DRIVE; }
float lps28_lsb_per_hpa(void) { return 2048.0f; }
void sense_set_slot_cb(sense_slot_cb_t cb) { (void)cb; }
bool sense_running(void) { return true; }

/* ---------------------------------------------------------------- plant */
#define TS      (-1)        /* duty sign that winds the cord (as in the simulation) */
#ifndef MDIR
#define MDIR    1           /* shaft angle direction per positive duty (rev 1 hardware: -1) */
#endif
#define WD      (TS * MDIR)  /* shaft angle direction that winds the cord */
#define F_RET   0.3         /* return magnet, N */
#define FS      15.0        /* cord force that stalls the motor at 100 % duty, N */
#define W_FREE  (2 * M_PI * 0.8)  /* rad/s at 100 % duty, unloaded */

static struct {
    double th;              /* output shaft angle, rad */
    double x_stop;          /* bottom stop, mm */
    int skin;
    double xs, ks;          /* skin contact position, stiffness N/mm */
    double ks2;             /* stiffening: + ks2 * depth^2, N/mm^2 */
    double hold;            /* < 0: off; else the arm cannot rise above this (held down) */
    double lift;            /* protection platform lift, mm */
    double x_arm, F, F_skin;
    double kc;              /* cord + structure stiffness, N/mm */
} P = {.x_stop = 6.4, .hold = -1, .kc = 30.0};
#define KC (P.kc)

static void plant_solve(void)
{
    double x_eff = WD * P.th * 2.0 - P.lift;
    double F, x;
    if (P.hold >= 0 && x_eff < P.hold) {            /* arm held down, cord slack */
        P.x_arm = P.hold;
        P.F = 0;
        P.F_skin = 0;
        return;
    }
    if (x_eff <= 0) {                               /* released past the top: slack */
        P.x_arm = 0;
        P.F = 0;
        P.F_skin = 0;
        return;
    }
    F = F_RET;
    x = x_eff - F / KC;
    if (P.skin && x > P.xs) {
        /* cord force = return magnet + skin: KC (x_eff - x) = F_RET + ks d + ks2 d^2, d = x - xs */
        double lo = P.xs, hi = x;
        for (int i = 0; i < 50; i++) {
            double m = 0.5 * (lo + hi), d = m - P.xs;
            if (KC * (x_eff - m) > F_RET + P.ks * d + P.ks2 * d * d) lo = m; else hi = m;
        }
        x = 0.5 * (lo + hi);
        F = KC * (x_eff - x);
    }
    if (x > P.x_stop) {
        x = P.x_stop;
        F = KC * (x_eff - P.x_stop);
    }
    if (x < 0) {
        x = 0;
    }
    P.x_arm = x;
    P.F = F;
    {
        double d = x - P.xs;
        P.F_skin = (P.skin && d > 0) ? P.ks * d + P.ks2 * d * d : 0;
    }
}

static double g_tau_m;          /* motor speed lag, s (0: none) */
static double g_w;              /* motor speed state, rad/s */
static double g_stiction;       /* duty below which the motor does not turn */
static double g_fric_n;         /* ... plus this much duty per N of cord force (gearbox friction under load) */
static double g_vup;            /* > 0: the arm rises at most this fast (mm/s), the cord goes loose */
static int g_reseat;            /* a lifted protection platform drops back as the cord is released */
static void plant_step(double dt)
{
    static double arm_prev;
    plant_solve();
    double d = g_jam || fabs(g_duty[0]) < g_stiction + g_fric_n * P.F ? 0 : g_duty[0];
    double w = W_FREE * d;
    if (d != 0 && TS * d > 0) {                     /* winding against the cord force */
        double f = 1 - P.F / (FS * fabs(d));
        w *= f > 0 ? f : 0;
    }
    if (g_tau_m > 0) {                              /* speeds up / stops with a lag (braked: 3x faster) */
        g_w += (w - g_w) * fmin(1.0, dt / (d != 0 ? g_tau_m : g_tau_m / 3));
        w = g_w;
    }
    if (w != 0) {
        double cord0 = WD * P.th * 2.0;
        P.th += MDIR * w * dt;
        double rel = cord0 - WD * P.th * 2.0;
        if (g_reseat && rel > 0) {
            P.lift = fmax(0.0, P.lift - rel);
        }
    }
    plant_solve();
    if (g_vup > 0 && arm_prev - P.x_arm > g_vup * dt) {
        P.x_arm = arm_prev - g_vup * dt;
        P.F = P.F_skin = 0;
    }
    arm_prev = P.x_arm;
}

static double nrm(void) { return ((rand() / (double)RAND_MAX) - 0.5) * 2.0; }

static void make_sample(sense_sample_t *s)
{
    memset(s, 0, sizeof(*s));
    const double t = g_now_us / 1e6;
    /* pressure: skin force -> 20 hPa/N, plus a 1.2 Hz pulse */
    double p_rel = g_finger + 20.0 * P.F_skin + (g_pulse + g_pulse_rel * 20.0 * P.F_skin) * sin(2 * M_PI * 1.2 * t);
    for (int l = 0; l < 9; l++) {
        double pr = (l < 3) ? p_rel : 0;
        s->p_abs[l] = (int32_t)((1013.0 + pr + 0.05 * nrm()) * 2048.0);
        s->p[l] = s->p_abs[l] - g_zero;
    }
    /* shaft sensor (sim_device model) */
    double th = P.th;
    double ph = th + 0.2 * sin(2 * th) + 0.08 * cos(3 * th);
    double u = 12 * cos(ph), w = 5 * sin(ph);
    double sx = 30 + u * cos(0.6) - w * sin(0.6), sz = -8 + u * sin(0.6) + w * cos(0.6);
    double x = P.x_arm + g_xp_off;
    double B[3] = {14 - 1.6 * x, -1 + 0.2 * x, -38 + 5.0 * x};   /* = sim_device._pv: strongest at the top */
    const double kb = 133.0 / 32768.0;
    for (int b = 0; b < 3; b++) {
        s->mag[b * 3][0] = (int16_t)lround((sx + 0.03 * nrm()) / kb);
        s->mag[b * 3][1] = (int16_t)lround(0.5 / kb);
        s->mag[b * 3][2] = (int16_t)lround((sz + 0.03 * nrm()) / kb);
        for (int a = 0; a < 3; a++) {
            s->mag[b * 3 + SENSE_PLAT_IDX][a] = (int16_t)lround((B[a] + 0.03 * nrm()) / kb);
        }
    }
}

static void run(double seconds)
{
    int slots = (int)(seconds * 200);
    for (int k = 0; k < slots; k++) {
        for (int i = 0; i < 5; i++) {
            plant_step(0.001);
            g_now_us += 1000;
            for (int m = 0; m < 3; m++) {
                if (g_jog_until[m] && g_now_us >= g_jog_until[m]) {
                    motor_brake(m);
                }
            }
        }
        sense_sample_t s;
        make_sample(&s);
        ctrl_on_slot(&s);
    }
}

/* ---------------------------------------------------------------- checks */
static int g_fail;
static void check(const char *name, int ok, const char *fmt, ...)
{
    va_list ap;
    printf("[%s] %-46s ", ok ? "PASS" : "FAIL", name);
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\n");
    g_fail += !ok;
}

static ctrl_status_t st(void)
{
    ctrl_status_t s;
    ctrl_get_status(0, &s);
    return s;
}

static void load_cal_ex(const char *path, int only_shaft);
static void load_cal(const char *path) { load_cal_ex(path, 0); }

static void run(double seconds);
static ctrl_status_t st(void);

/* Scale calibration, as on the bench: rubber (skin model) under the head, step the
 * position, wait, read the "scale" (true skin force) and the device estimates. */
static void upload_force(void)
{
    float px[FT_MAX], pN[FT_MAX], sx[FT_MAX], sN[FT_MAX];   /* sx: stretch, logged only */
    int n = 0;
    ctrl_cal_force_off(0);                 /* the old force calibration must not act during the run */
    P.skin = 1; P.xs = 1.5; P.ks = 4.0;
    for (float pos = 1.25f; pos <= 3.51f && n < FT_MAX; pos += 0.25f) {
        ctrl_pos(0, pos);
        run(2.0);
        double sp = 0, ss = 0, sf = 0;
        for (int k = 0; k < 20; k++) {             /* average 1 s */
            run(0.05);
            ctrl_status_t q = st();
            sp += q.p_dc; ss += q.x_shaft - q.x_plat; sf += P.F_skin;
        }
        px[n] = sp / 20; sx[n] = ss / 20; pN[n] = sN[n] = sf / 20;
        n++;
    }
    /* tables need increasing x (host does the same: sort + enforce) */
    for (int a = 1; a < n; a++) {
        if (px[a] <= px[a - 1]) px[a] = px[a - 1] + 0.01f;
    }
    if (ctrl_cal_force(0, n) || ctrl_cal_ftab(0, 0, px, pN, n)) {
        printf("force upload failed\n");
        exit(2);
    }
    char why[200];
    esp_err_t e = ctrl_cal_commit(0, why, sizeof(why));
    printf("force cal: %d points, %.0f..%.0f hPa, stretch %.3f..%.3f mm for %.1f..%.1f N -> %d\n",
           n, px[0], px[n - 1], sx[0], sx[n - 1], pN[0], pN[n - 1], e);
    ctrl_idle(0);
    run(0.2);
    ctrl_clear(0);     /* holding up to ~8 N on the skin while recording the table may flag a
                        * stall (by design); the force tests check faults of force control only */
}

/* ---- press / force: how fast the true value gets there and stays (Dec 2026: the old
 * target-creeping loop took > 15 s on the device). truth(): true pressure or force. ---- */
typedef struct {
    double reach;       /* s until the true value entered +-tol for good, < 0: never */
    double peak;        /* highest true value */
    int starts;         /* motor starts (braked -> driven) */
    int starts_after;   /* ... after reaching */
} seek_res_t;

static double truth_p(void) { return 20.0 * P.F_skin; }
static double truth_f(void) { return P.F_skin; }

static seek_res_t seek_run(double secs, double target, double tol, double (*truth)(void))
{
    seek_res_t r = {.reach = -1};
    int was_driving = 0, k_reach = -1;
    for (int k = 0; k < (int)(secs * 200); k++) {
        run(0.005);
        double v = truth();
        r.peak = fmax(r.peak, v);
        if (fabs(v - target) <= tol) {
            if (k_reach < 0) k_reach = k;
        } else {
            k_reach = -1;
        }
        int drv = !g_brake[0] && g_duty[0] != 0;
        if (drv && !was_driving) {
            r.starts++;
            r.starts_after += k_reach >= 0;
        }
        was_driving = drv;
    }
    r.reach = k_reach >= 0 ? k_reach * 0.005 : -1;
    return r;
}

static void load_cal_ex(const char *path, int only_shaft)
{
    FILE *f = fopen(path, "r");
    if (!f) {
        printf("cannot open %s\n", path);
        exit(2);
    }
    char line[1024];
    while (fgets(line, sizeof(line), f)) {
        char *tok[64];
        int n = 0;
        for (char *t = strtok(line, " \r\n"); t && n < 64; t = strtok(NULL, " \r\n")) {
            tok[n++] = t;
        }
        if (n < 3 || strcmp(tok[0], "cal")) {
            continue;
        }
        if (only_shaft && (!strcmp(tok[2], "plat") || !strcmp(tok[2], "tab"))) {
            continue;
        }
        int b = tok[1][0] - 'A';
        esp_err_t e = ESP_FAIL;
        if (!strcmp(tok[2], "shaft")) {
            e = ctrl_cal_shaft(b, atof(tok[3]), atof(tok[4]), atof(tok[5]), atof(tok[6]), atof(tok[7]));
        } else if (!strcmp(tok[2], "lut")) {
            int16_t v[64];
            for (int i = 4; i < n; i++) v[i - 4] = (int16_t)atoi(tok[i]);
            e = ctrl_cal_lut(b, atoi(tok[3]), v, n - 4);
        } else if (!strcmp(tok[2], "plat")) {
            float ax[3] = {atof(tok[4]), atof(tok[5]), atof(tok[6])};
            float ce[3] = {atof(tok[7]), atof(tok[8]), atof(tok[9])};
            e = ctrl_cal_plat(b, atoi(tok[3]), n > 13 ? atoi(tok[13]) : atoi(tok[3]), ax, ce, atof(tok[10]),
                              atof(tok[11]), atoi(tok[12]));
        } else if (!strcmp(tok[2], "tab")) {
            float mm[32], sg[32];
            int m = 0;
            for (int i = 4; i + 1 < n; i += 2, m++) { mm[m] = atof(tok[i]); sg[m] = atof(tok[i + 1]); }
            e = ctrl_cal_tab(b, atoi(tok[3]), mm, sg, m);
        } else if (!strcmp(tok[2], "commit")) {
            char why[200];
            e = ctrl_cal_commit(b, why, sizeof(why));
            printf("commit: %s\n", why);
        }
        if (e != ESP_OK) {
            printf("cal command failed: %s ...\n", tok[2]);
            exit(2);
        }
    }
    fclose(f);
}

int main(int argc, char **argv)
{
    srand(1);
    load_cal(argc > 1 ? argv[1] : "cal_A.txt");
    ctrl_status_t s;

    run(1.0);
    s = st();
    check("calibration committed (shaft + platform)", s.cal_shaft && s.cal_plat, "shaft=%d plat=%d", s.cal_shaft, s.cal_plat);
    check("idle at top: estimates near 0", s.have_xs && s.have_xp && fabs(s.x_shaft) < 0.15 &&
          fabs(s.x_plat) < 0.15 && s.p0_ok,
          "xs=%.3f xp=%.3f p0_ok=%d", s.x_shaft, s.x_plat, s.p0_ok);

    ctrl_pos(0, 3.0f);
    run(6.0);
    s = st();
    check("pos 3.0 mm", fabs(s.x_shaft - 3.0) < 0.1 && fabs(P.x_arm - 3.0) < 0.2 && s.fault == 0,
          "xs=%.3f xp=%.3f arm=%.3f fault=0x%02x", s.x_shaft, s.x_plat, P.x_arm, s.fault);

    ctrl_pos(0, 0.5f);
    run(5.0);
    s = st();
    check("pos 0.5 mm (release)", fabs(s.x_shaft - 0.5) < 0.1 && s.fault == 0,
          "xs=%.3f xp=%.3f fault=0x%02x", s.x_shaft, s.x_plat, s.fault);

    P.skin = 1; P.xs = 1.5; P.ks = 4.0;
    ctrl_press(0, 80.0f);
    run(15.0);
    s = st();
    check("press 80 hPa on skin", fabs(s.p_dc - 80) < 6 && s.fault == 0,
          "p_dc=%.1f xs=%.3f arm=%.3f F=%.2fN fault=0x%02x", s.p_dc, s.x_shaft, P.x_arm, P.F, s.fault);

    /* "press zero" / "press zero clear" while the control runs */
    g_zero = 1013 * 2048;
    run(3.0);
    s = st();
    check("pressure zero does not disturb the control", fabs(s.p_dc - 80) < 6 && s.fault == 0 && s.mode == CTRL_PRESS,
          "p_dc=%.1f xs=%.3f fault=0x%02x", s.p_dc, s.x_shaft, s.fault);

    /* arm held down while releasing: the release waits for it, the cord does not go loose */
    ctrl_idle(0);
    run(0.2);
    P.skin = 0;
    P.hold = P.x_arm;
    ctrl_pos(0, 0.5f);
    run(4.0);
    s = st();
    check("release waits for a held arm", !(s.fault & CF_SLACK) && s.x_plat - s.x_shaft < 0.3 && s.mode == CTRL_POS,
          "fault=0x%02x mode=%s xs=%.3f xp=%.3f hold=%.2f", s.fault, ctrl_mode_name(s.mode), s.x_shaft, s.x_plat, P.hold);
    P.hold = -1;
    run(4.0);
    s = st();
    check("arm let go: the release goes on to the target", fabs(s.x_shaft - 0.5) < 0.1 && s.fault == 0,
          "xs=%.3f fault=0x%02x", s.x_shaft, s.fault);

    /* arm pushed down 0.6 mm while holding a position: re-tension, then back to the target */
    ctrl_pos(0, 2.0f);
    run(4.0);
    P.hold = P.x_arm + 0.6;
    run(3.0);
    s = st();
    check("slack detected and re-tensioned", (s.fault & CF_SLACK) && fabs(s.x_plat - s.x_shaft) < 0.3 &&
          s.mode == CTRL_POS, "fault=0x%02x mode=%s xs=%.3f xp=%.3f hold=%.2f", s.fault, ctrl_mode_name(s.mode),
          s.x_shaft, s.x_plat, P.hold);
    P.hold = -1;
    run(4.0);
    s = st();
    check("pushed arm let go: back to the target", fabs(s.x_shaft - 2.0) < 0.1 && s.x_target == 2.0f,
          "xs=%.3f target=%.2f", s.x_shaft, s.x_target);
    ctrl_clear(0);

    /* the arm rises slower than the motor releases (seen on B, C: target lost, arm stuck down) */
    ctrl_pos(0, 4.5f);
    run(5.0);
    g_vup = 1.5;
    ctrl_pos(0, 1.0f);
    double gap = 0;
    for (int k = 0; k < 1000; k++) {
        run(0.005);
        gap = fmax(gap, st().x_plat - st().x_shaft);
    }
    s = st();
    check("slow arm: release paced, reaches the target", fabs(s.x_shaft - 1.0) < 0.1 && !(s.fault & CF_SLACK) &&
          gap < 0.3 && s.mode == CTRL_POS, "xs=%.3f xp=%.3f max gap=%.2f fault=0x%02x mode=%s", s.x_shaft, s.x_plat,
          gap, s.fault, ctrl_mode_name(s.mode));
    g_vup = 0;
    ctrl_clear(0);

    /* resting at the bottom with the arm sensor reading 0.33 mm beyond the cord (B, 15 Dec):
     * a move up must not be paused for ever */
    ctrl_pos(0, 4.5f);
    run(4.0);
    ctrl_idle(0);
    g_xp_off = 0.33;
    run(0.5);
    ctrl_clear(0);
    ctrl_pos(0, 1.0f);
    run(4.0);
    s = st();
    check("arm sensor offset at the bottom: still moves up", fabs(s.x_shaft - 1.0) < 0.1 && s.mode == CTRL_POS,
          "xs=%.3f xp=%.3f mode=%s fault=0x%02x", s.x_shaft, s.x_plat, ctrl_mode_name(s.mode), s.fault);
    g_xp_off = 0;
    run(1.0);
    ctrl_clear(0);

    /* slack seen by an IDLE branch (e.g. a wrong calibration): report only, never drive */
    ctrl_idle(0);
    run(0.5);
    P.hold = P.x_arm;
    P.th -= WD * 0.5;                   /* shaft released 1 mm behind the controller's back */
    double th_idle = P.th;
    run(3.0);
    s = st();
    check("idle branch: slack reported, motor not driven", (s.fault & CF_SLACK) && s.mode == CTRL_IDLE &&
          fabs(P.th - th_idle) < 1e-9,
          "fault=0x%02x mode=%s dth=%.4f rad", s.fault, ctrl_mode_name(s.mode), P.th - th_idle);
    P.th += WD * 0.5;
    P.hold = -1;
    run(0.5);
    ctrl_clear(0);

    /* breakaway, protection platform held up (2 mm): unwinds, gives up, stays latched */
    ctrl_pos(0, 3.0f);
    run(5.0);
    P.lift = 2.0;
    run(0.05);
    s = st();
    check("breakaway within 50 ms -> unwind", (s.fault & CF_BREAKAWAY) && s.mode == CTRL_UNWIND,
          "fault=0x%02x mode=%s xs=%.3f xp=%.3f", s.fault, ctrl_mode_name(s.mode), s.x_shaft, s.x_plat);
    check("motion refused while latched", ctrl_pos(0, 1.0f) == ESP_ERR_NOT_ALLOWED && st().mode == CTRL_UNWIND, "");
    run(6.0);
    s = st();
    check("held up: unwind gives up, latched, cord on budget", s.mode == CTRL_IDLE && (s.fault & CF_BREAKAWAY) &&
          s.x_shaft > 0.3 && s.x_shaft < 0.75, "mode=%s fault=0x%02x xs=%.3f xp=%.3f", ctrl_mode_name(s.mode),
          s.fault, s.x_shaft, s.x_plat);
    double th_gave = P.th;
    run(1.0);
    check("held up: no retry by itself", st().mode == CTRL_IDLE && fabs(P.th - th_gave) < 1e-9, "");
    P.lift = 0;
    run(0.5);
    ctrl_clear(0);

    /* breakaway, then the platform is free: it drops back onto its magnets as the cord is given back */
    g_reseat = 1;
    ctrl_pos(0, 3.0f);
    run(5.0);
    double arm0 = P.x_arm;
    P.lift = 2.0;
    run(6.0);
    s = st();
    check("breakaway: unwound until cord and arm agree", s.mode == CTRL_IDLE && s.fault == 0 && P.lift < 0.25 &&
          fabs(s.x_shaft - s.x_plat) < 0.25 && P.x_arm > arm0 - 2.2,
          "mode=%s fault=0x%02x lift=%.2f xs=%.3f xp=%.3f", ctrl_mode_name(s.mode), s.fault, P.lift, s.x_shaft,
          s.x_plat);
    ctrl_pos(0, 3.0f);
    run(5.0);
    s = st();
    check("breakaway: the arm can be pulled down again", s.mode == CTRL_POS && s.fault == 0 && P.x_arm > 2.8 &&
          P.lift < 0.25, "arm=%.2f fault=0x%02x", P.x_arm, s.fault);

    /* STOP during the unwind wins; clear resumes it */
    P.lift = 2.0;
    run(0.1);
    ctrl_idle(0);
    th_gave = P.th;
    run(1.0);
    s = st();
    check("unwind: STOP holds it", s.mode == CTRL_IDLE && (s.fault & CF_BREAKAWAY) && fabs(P.th - th_gave) < 0.03,   /* one slot until the brake */
          "mode=%s fault=0x%02x dth=%.4f rad", ctrl_mode_name(s.mode), s.fault, P.th - th_gave);
    ctrl_clear(0);
    run(6.0);
    s = st();
    check("unwind: clear resumes it", s.mode == CTRL_IDLE && s.fault == 0 && P.lift < 0.25, "mode=%s lift=%.2f",
          ctrl_mode_name(s.mode), P.lift);

    /* rewind with the arm behind the cord by less than the breakaway threshold */
    ctrl_pos(0, 2.0f);
    run(4.0);
    ctrl_idle(0);
    P.lift = 0.7;
    run(0.5);
    s = st();
    check("small lift: idle, no breakaway", s.mode == CTRL_IDLE && !(s.fault & CF_BREAKAWAY), "fault=0x%02x",
          s.fault);
    check("rewind (unwind) accepted", ctrl_rewind(0) == ESP_OK && st().mode == CTRL_UNWIND, "");
    run(4.0);
    s = st();
    check("rewind: unwound until they agree", s.mode == CTRL_IDLE && s.fault == 0 && P.lift < 0.25 &&
          fabs(s.x_shaft - s.x_plat) < 0.25, "lift=%.2f xs=%.3f xp=%.3f", P.lift, s.x_shaft, s.x_plat);

    /* fast push: the arm keeps going (3 mm in 0.2 s) after the guard tripped at 1 mm; the
     * unwind must follow the whole mismatch, not stop at the first one + 0.5 mm */
    ctrl_pos(0, 4.0f);
    run(6.0);
    for (int k = 0; k < 20; k++) {
        P.lift += 0.15;
        run(0.01);
    }
    check("fast push: unwinding", st().mode == CTRL_UNWIND, "mode=%s", ctrl_mode_name(st().mode));
    run(6.0);
    s = st();
    check("fast push: unwound until cord and arm agree", s.mode == CTRL_IDLE && s.fault == 0 && P.lift < 0.25 &&
          fabs(s.x_shaft - s.x_plat) < 0.25, "mode=%s fault=0x%02x lift=%.2f xs=%.3f xp=%.3f",
          ctrl_mode_name(s.mode), s.fault, P.lift, s.x_shaft, s.x_plat);
    g_reseat = 0;
    P.lift = 0;
    ctrl_pos(0, 0.0f);
    run(4.0);
    ctrl_clear(0);

    /* overpressure */
    ctrl_param_set("pmax", 100);
    P.skin = 1; P.xs = 1.0; P.ks = 10.0;
    ctrl_pos(0, 3.5f);
    run(8.0);
    s = st();
    check("overpressure -> relief", (s.fault & CF_OVERPRESS) && s.p_dc < 100 && s.mode == CTRL_IDLE,
          "fault=0x%02x p_dc=%.1f mode=%s arm=%.2f", s.fault, s.p_dc, ctrl_mode_name(s.mode), P.x_arm);
    ctrl_param_set("pmax", 1000);
    ctrl_clear(0);

    /* stall at a mechanical stop short of the calibrated travel; cord stretch must not look like breakaway */
    P.skin = 0;
    P.x_stop = 5.0;
    ctrl_pos(0, 6.0f);
    double peak = 0;
    for (int k = 0; k < 1200; k++) {
        run(0.005);
        peak = fmax(peak, fabs(g_duty[0]));
    }
    s = st();
    check("stall at an early stop, no false breakaway", (s.fault & CF_STALL) && !(s.fault & CF_BREAKAWAY),
          "fault=0x%02x xs=%.3f xp=%.3f F=%.1fN", s.fault, s.x_shaft, s.x_plat, P.F);
    check("stall reported only at the duty cap", peak > s_cfg.dmax - 0.02 && peak <= s_cfg.dmax + 1e-6,
          "peak duty=%.2f", peak);

    /* ---- 0.2 mm steps against a growing load with friction (force calibration on the bench,
     * Dec 2026): the arm stopped a few hundredths short of a step at ~33 % duty and the stall
     * guard fired. It must reach every step, then hold braked without hunting. ---- */
    P.x_stop = 6.4;
    ctrl_idle(0);
    ctrl_clear(0);
    ctrl_pos(0, 0.0f);
    run(4.0);
    P.skin = 1; P.xs = 0.5; P.ks = 3.0;
    g_stiction = 0.28; g_fric_n = 0.04;
    double worst = 0;
    int rev_max = 0, faults = 0, braked = 1;
    for (int k = 1; k <= 12; k++) {
        float tgt = 0.2f * k;
        ctrl_pos(0, tgt);
        int rev = 0;
        double dprev = 0;
        for (int i = 0; i < 600; i++) {         /* 3 s per step */
            run(0.005);
            if (g_duty[0] != 0) {
                rev += dprev != 0 && g_duty[0] * dprev < 0;
                dprev = g_duty[0];
            }
        }
        s = st();
        worst = fmax(worst, fabs(s.x_shaft - tgt));
        rev_max = rev > rev_max ? rev : rev_max;
        faults |= s.fault;
        braked &= g_brake[0];
    }
    check("0.2 mm steps against load + friction: reached", worst < 2 * s_cfg.deadband + 0.01 && !(faults & CF_STALL),
          "worst error=%.3f mm fault=0x%02x F=%.1fN", worst, faults, P.F);
    check("... then held braked, no hunting", rev_max <= 1 && braked, "reversals/step=%d braked=%d", rev_max, braked);
    g_stiction = g_fric_n = 0;
    P.skin = 0;
    ctrl_pos(0, 0.0f);
    run(4.0);
    ctrl_clear(0);

    /* ---- waving: B and C borrow the calibration (and see the sensors) of A ---- */
    P.x_stop = 6.4;
    ctrl_clear(0);
    ctrl_pos(0, 2.0f);
    run(4.0);
    ctrl_clear(0);
    check("wave: bad arguments refused", ctrl_wave(NAN, 4) == ESP_ERR_INVALID_ARG &&
          ctrl_wave(3, 0.1f) == ESP_ERR_INVALID_ARG && st().mode == CTRL_POS, "");
    s_cal[1] = s_cal[2] = s_cal[0];
    ctrl_wave(3.0f, 4.0f);
    double jump = 0, prev = P.x_arm, sum_err = 0, lag = 0, lo = 9, hi = -9;
    for (int k = 0; k < 4000; k++) {            /* 20 s */
        run(0.005);
        jump = fmax(jump, fabs(s_br[0].x_target - prev));
        prev = s_br[0].x_target;
        if (k >= 800) {                         /* after the fade-in */
            sum_err = fmax(sum_err, fabs(s_br[0].x_target + s_br[1].x_target + s_br[2].x_target - 4.5));
            lag = fmax(lag, fabs(s_br[0].x_target - s_br[0].x_shaft));
            lo = fmin(lo, P.x_arm);
            hi = fmax(hi, P.x_arm);
        }
    }
    s = st();
    check("wave: follows the sine, no faults", lag < 0.4 && lo < 0.2 && hi > 2.7 && hi < 3.2 &&
          s.fault == 0 && s.mode == CTRL_WAVE,
          "arm %.2f..%.2f lag=%.2f fault=0x%02x mode=%s", lo, hi, lag, s.fault, ctrl_mode_name(s.mode));
    check("wave: 120 deg apart, target without jumps", sum_err < 0.01 && jump < 0.25, "sum_err=%.4f jump=%.3f",
          sum_err, jump);
    ctrl_link_lost();
    run(4.0);
    s = st();
    check("wave: link lost -> top", s.mode == CTRL_POS && fabs(s.x_shaft) < 0.15, "xs=%.3f", s.x_shaft);
    s_br[1].fault = CF_BREAKAWAY;
    check("wave: refused with a latched breakaway", ctrl_wave(3, 4) == ESP_ERR_NOT_ALLOWED && st().mode == CTRL_POS, "");
    ctrl_all_idle();
    memset(&s_cal[1], 0, 2 * sizeof(s_cal[0]));
    ctrl_clear(1);

    /* ---- with a stored zero the pressure is the zeroed one, also if the reference is
     * taken while pressing (stream started with the arms down) ---- */
    g_finger = 50;
    ctrl_zero();
    run(1.0);
    s = st();
    check("zero stored: p_dc = zeroed pressure", fabs(s.p_dc - 50) < 3, "p_dc=%.1f (expected 50)", s.p_dc);
    g_finger = 0;
    run(1.0);

    /* ---- press beyond what the arm can reach (blocked): it stops pushing and holds there,
     * the target does not run away ---- */
    P.x_stop = 3.0; P.skin = 0;
    ctrl_press(0, 500.0f);
    run(6.0);
    s = st();
    check("press unreachable: holds where blocked, flagged", fabs(s.x_target - s.x_shaft) < 0.31 &&
          s.mode == CTRL_PRESS && (s.fault & CF_STALL) && fabs(g_duty[0]) < 0.02,
          "target=%.2f xs=%.2f duty=%.2f mode=%s fault=0x%02x", s.x_target, s.x_shaft, g_duty[0],
          ctrl_mode_name(s.mode), s.fault);
    ctrl_pos(0, 1.0f);
    run(3.0);
    s = st();
    check("then back up at once", fabs(s.x_shaft - 1.0) < 0.1, "xs=%.2f", s.x_shaft);
    P.x_stop = 6.4;
    ctrl_clear(0);

    /* ---- press with nothing under the head: down to the calibrated bottom (6.35 mm, the
     * stop is right there), hold above it, never stall against the stop ---- */
    P.x_stop = 6.3; P.skin = 0;
    ctrl_pos(0, 5.0f);
    run(4.0);
    ctrl_clear(0);
    ctrl_press(0, 500.0f);
    double th_b = 0;
    for (int k = 0; k < 2; k++) {
        run(4.0);
        if (k == 0) th_b = P.th;
    }
    s = st();
    check("press, nothing to press: holds above the bottom, no stall",
          s.mode == CTRL_PRESS && !(s.fault & CF_STALL) && (s.fault & CF_RANGE) && s.x_target < 6.16 &&
          s.x_shaft > 6.0 && fabs(P.th - th_b) < 1e-3 && fabs(g_duty[0]) < 0.02,
          "mode=%s fault=0x%02x target=%.2f xs=%.2f duty=%.2f", ctrl_mode_name(s.mode), s.fault, s.x_target,
          s.x_shaft, g_duty[0]);
    ctrl_pos(0, 1.0f);
    run(4.0);
    P.x_stop = 6.4;
    ctrl_clear(0);

    /* ---- finger on the sensor: relief must stop at the top, not unwind the cord ---- */
    ctrl_clear(0);
    ctrl_pos(0, 1.0f);
    run(3.0);
    g_finger = 1200;
    run(8.0);
    s = st();
    check("held overpressure: relief stops at the top", (s.fault & CF_OVERPRESS) && s.x_shaft > -0.15 &&
          s.x_shaft < 0.1 && s.mode == CTRL_IDLE, "xs=%.3f fault=0x%02x", s.x_shaft, s.fault);
    g_finger = 0;
    run(3.0);
    ctrl_clear(0);
    check("rewind refused without loose cord", ctrl_rewind(0) == ESP_ERR_NOT_FOUND, "");

    /* ---- cord 3.9 mm loose when the sampling starts (seen on C: -3.92 read as +8.65) ---- */
    P.th = -3.9 / (2.0 * WD);
    g_now_us += 1000000;
    run(0.5);
    s = st();
    check("turn picked from the arm: loose, not breakaway", fabs(s.x_shaft + 3.9) < 0.15 &&
          (s.fault & CF_SLACK) && !(s.fault & CF_BREAKAWAY), "xs=%.3f fault=0x%02x", s.x_shaft, s.fault);
    g_jam = 1;
    ctrl_rewind(0);
    run(4.0);
    s = st();
    check("rewind with a blocked motor gives up", s.mode == CTRL_IDLE && (s.fault & CF_STALL) && s.duty == 0,
          "mode=%s fault=0x%02x", ctrl_mode_name(s.mode), s.fault);
    g_jam = 0;
    g_stiction = 0.6;
    ctrl_rewind(0);
    run(10.0);
    s = st();
    check("rewind through 60 % friction: taut, faults clear", s.mode == CTRL_IDLE && s.fault == 0 &&
          s.x_plat - s.x_shaft < 0.2 && s.x_shaft < 0.3, "xs=%.3f xp=%.3f mode=%s fault=0x%02x",
          s.x_shaft, s.x_plat, ctrl_mode_name(s.mode), s.fault);
    g_stiction = 0;

    /* ---- force control ---- */
    P.x_stop = 6.4;
    ctrl_idle(0);
    ctrl_clear(0);
    ctrl_pos(0, 0.0f);
    run(4.0);
    upload_force();
    s = st();
    check("force-only upload keeps shaft + platform", s.cal_shaft && s.cal_plat && s.cal_force,
          "cal=%d%d%d", s.cal_shaft, s.cal_plat, s.cal_force);
    run(1.0);
    P.skin = 1; P.xs = 1.5; P.ks = 4.0;
    ctrl_force(0, 3.0f);
    run(15.0);
    s = st();
    check("force 3.0 N from pressure", fabs(P.F_skin - 3.0) < 0.3 && s.fault == 0,
          "true=%.2fN est=%.2fN arm=%.2f fault=0x%02x", P.F_skin, s.f_est, P.x_arm, s.fault);

    /* a calibration stored before the stretch source was removed (f_src = 1, stretch table
     * present): same layout, the force still comes from the pressure table */
    s_cal[0].f_src = 1;
    s_cal[0].fs_n = 2;
    s_cal[0].fs_x[0] = 0; s_cal[0].fs_x[1] = 1; s_cal[0].fs_N[0] = 0; s_cal[0].fs_N[1] = 100;
    run(0.5);
    s = st();
    check("old stored f_src=stretch: force from pressure", s.have_f && fabs(s.f_est - P.F_skin) < 0.4,
          "true=%.2fN est=%.2fN", P.F_skin, s.f_est);
    /* zero drifted below 0 hPa (temperature): the force follows below 0 N, not cut flat */
    {
        static const float tx[3] = {-30, 0, 300}, tN[3] = {-0.15f, 0, 2.0f};
        ctrl_cal_force(0, 3);
        ctrl_cal_ftab(0, 0, tx, tN, 3);
        char w2[200];
        ctrl_cal_commit(0, w2, sizeof(w2));
        ctrl_idle(0);
        P.skin = 0;
        run(1.0);
        g_finger = -10;
        run(0.5);
        s = st();
        check("negative zeroed pressure -> negative force", s.have_f && s.f_est < -0.03 && s.f_est > -0.07,
              "p_dc=%.1f est=%.3fN", s.p_dc, s.f_est);
        g_finger = 0;
        run(0.5);
    }
    check("cal force refuses < 2 or > 16 points", ctrl_cal_force(0, 1) == ESP_ERR_INVALID_ARG &&
          ctrl_cal_force(0, FT_MAX + 1) == ESP_ERR_INVALID_ARG, "");
    ctrl_idle(0);
    ctrl_clear(0);

    upload_force();
    ctrl_param_set("fmax", 4.0f);
    ctrl_pos(0, 4.5f);
    run(8.0);
    s = st();
    check("force > fmax -> relief", (s.fault & CF_OVERPRESS) && s.mode == CTRL_IDLE && P.F_skin < 4.0,
          "fault=0x%02x mode=%s true=%.2fN", s.fault, ctrl_mode_name(s.mode), P.F_skin);
    ctrl_param_set("fmax", 8.0f);
    ctrl_clear(0);

    /* ---- press / force: fast. Gearbox friction that grows with the load (bench), a pulse
     * that grows with the pressure (10 %), soft / medium / stiffening tissue ---- */
    {
        static const struct { double ks, ks2; const char *name; } tis[] = {
            {1.5, 0.0, "soft"}, {3.0, 0.0, "medium"}, {0.5, 4.0, "stiffening"}};
        g_stiction = 0.28; g_fric_n = 0.04; g_pulse = 1.0; g_pulse_rel = 0.1;
        for (int i = 0; i < 3; i++) {
            ctrl_pos(0, 0.0f);
            run(4.0);
            ctrl_clear(0);
            P.skin = 1; P.xs = 1.5; P.ks = tis[i].ks; P.ks2 = tis[i].ks2;
            const double tgt = 100;
            ctrl_press(0, (float)tgt);
            seek_res_t q = seek_run(12.0, tgt, 0.06 * tgt, truth_p);
            char name[64];
            snprintf(name, sizeof(name), "press 100 hPa, %s tissue: fast", tis[i].name);
            s = st();
            check(name, q.reach >= 0 && q.reach < 6.0 && q.peak < 1.15 * tgt && q.starts <= 7 && q.starts_after <= 1 &&
                  s.fault == 0 && s.mode == CTRL_PRESS, "reached in %.2f s, peak %.0f, motor starts %d (%d after) fault=0x%02x",
                  q.reach, q.peak, q.starts, q.starts_after, s.fault);
        }

        /* force, then new levels while holding (a sweep): the stiffness is kept */
        ctrl_pos(0, 0.0f);
        run(4.0);
        ctrl_clear(0);
        P.ks = 3.0; P.ks2 = 0;
        static const float lv[] = {2.0f, 4.0f, 1.0f};
        for (int i = 0; i < 3; i++) {
            ctrl_force(0, lv[i]);
            seek_res_t q = seek_run(10.0, lv[i], 0.06 * lv[i] + 0.05, truth_f);
            char name[64];
            snprintf(name, sizeof(name), "force %.0f N%s: fast", lv[i], i ? " (next level)" : "");
            s = st();
            check(name, q.reach >= 0 && q.reach < (i ? 4.5 : 6.0) && q.peak < 1.15 * fmax(lv[i], i ? lv[i - 1] : 0) + 0.1 &&
                  q.starts_after <= 1 && s.fault == 0, "reached in %.2f s, peak %.2f N, motor starts %d (%d after) fault=0x%02x",
                  q.reach, q.peak, q.starts, q.starts_after, s.fault);
        }

        /* the tissue gives way while holding (relaxing, the wrist moves): steps back to it */
        P.xs += 0.15;
        seek_res_t q = seek_run(8.0, 1.0, 0.11, truth_f);
        s = st();
        check("force held: tissue gave way -> back to it", q.reach >= 0 && q.reach < 6.0 && s.fault == 0,
              "reached in %.2f s, true=%.2f N, motor starts %d", q.reach, P.F_skin, q.starts);
        /* ---- fine moves: a motor that takes ~8 ms to spin up, a stiff wrist (Dec 2026 on the
         * device: 1.5 -> 1.2 N did nothing, the move was below what a position move can do;
         * and every new Force after a STOP approached again: big steps in the data) ---- */
        g_tau_m = 0.008;
        g_stiction = 0.28; g_fric_n = 0.04; g_pulse = 1.0; g_pulse_rel = 0.1;
        ctrl_pos(0, 0.0f);
        run(4.0);
        ctrl_clear(0);
        P.skin = 1; P.xs = 1.5; P.ks = 12.0; P.ks2 = 0;
        ctrl_force(0, 1.5f);
        q = seek_run(10.0, 1.5, 0.06 * 1.5 + 0.05, truth_f);
        check("stiff wrist: force 1.5 N", q.reach >= 0 && q.reach < 6.0, "reached in %.2f s, true=%.2f N, motor starts %d",
              q.reach, P.F_skin, q.starts);
        double x0 = s_br[0].x_shaft;
        int jogs0 = g_jogs;
        ctrl_force(0, 1.2f);
        q = seek_run(8.0, 1.2, 0.06 * 1.2 + 0.03, truth_f);
        check("stiff wrist: 1.5 -> 1.2 N acts, fine moves only", q.reach >= 0 && q.reach < 4.0 && g_jogs > jogs0 &&
              fabs(s_br[0].x_shaft - x0) < 0.12, "reached in %.2f s, true=%.2f N, cord %.3f mm, %d pulses",
              q.reach, P.F_skin, s_br[0].x_shaft - x0, g_jogs - jogs0);

        /* STOP, the tissue relaxes, Force again: from here, no new approach */
        ctrl_idle(0);
        run(1.0);
        P.xs += 0.02;
        run(2.0);
        x0 = s_br[0].x_shaft;
        double f0 = P.F_skin, xmax = 0;
        ctrl_force(0, 1.2f);
        int reach_k = -1;
        for (int k = 0; k < 1600; k++) {
            run(0.005);
            xmax = fmax(xmax, fabs(s_br[0].x_shaft - x0));
            if (fabs(P.F_skin - 1.2) <= 0.06 * 1.2 + 0.03) { if (reach_k < 0) reach_k = k; } else reach_k = -1;
        }
        check("STOP, relaxed, Force again: fine, no approach", reach_k >= 0 && reach_k * 0.005 < 4.0 && xmax < 0.12,
              "%.2f -> %.2f N in %.2f s, cord moved at most %.3f mm", f0, P.F_skin, reach_k * 0.005, xmax);

        /* holding through slow drift (0.05 mm/min) and Mayer waves (0.1 Hz): small, spaced corrections */
        P.ks = 4.0;
        ctrl_force(0, 2.0f);
        run(10.0);
        const double xs0 = P.xs;
        jogs0 = g_jogs;
        double jump = 0, f_prev = P.F_skin, worst = 0;
        int k_jog = -100, njog = 0;
        for (int k = 0; k < 90 * 200; k++) {
            const double t = k * 0.005;
            P.xs = xs0 - 0.05 * t / 60.0 + 0.01 * sin(2 * M_PI * 0.1 * t);
            run(0.005);
            if (g_jogs != jogs0 + njog) {
                njog = g_jogs - jogs0;
                k_jog = k;
                f_prev = P.F_skin;
            }
            if (k == k_jog + 40) {
                jump = fmax(jump, fabs(P.F_skin - f_prev));     /* what one correction did (0.2 s) */
            }
            if (k > 30 * 200) {
                worst = fmax(worst, fabs(P.F_skin - 2.0));
            }
        }
        s = st();
        check("holding through drift + Mayer waves: small corrections", njog >= 1 && njog <= 12 && jump < 0.1 &&
              worst < 0.25 && s.mode == CTRL_FORCE && s.fault == 0,
              "%d pulses in 90 s, largest change by one %.3f N, worst error %.2f N", njog, jump, worst);

        /* track 0: holding never moves */
        ctrl_param_set("track", 0);
        jogs0 = g_jogs;
        double th0 = P.th;
        for (int k = 0; k < 30 * 200; k++) {
            P.xs = xs0 - 0.05 - 0.05 * k * 0.005 / 60.0;
            run(0.005);
        }
        check("track 0: holding never moves", g_jogs == jogs0 && fabs(P.th - th0) < 1e-6, "pulses %d, dth %.5f",
              g_jogs - jogs0, P.th - th0);
        ctrl_param_set("track", 1);
        g_tau_m = 0; g_w = 0;
        g_stiction = g_fric_n = 0; g_pulse = 2.0; g_pulse_rel = 0;
        P.skin = 0; P.xs = 1.5; P.ks = 4.0;
        ctrl_pos(0, 0.0f);
        run(4.0);
        ctrl_clear(0);
    }

    load_cal_ex(argc > 1 ? argv[1] : "cal_A.txt", 1);   /* shaft only */
    s = st();
    check("shaft-only re-upload invalidates platform", s.cal_shaft && !s.cal_plat, "cal=%d%d%d",
          s.cal_shaft, s.cal_plat, s.cal_force);

    /* probe (shaft calibration only): the right direction from the top must not trip the
     * wrong-direction check; the wrong one from half-way down must stop within ~0.5 mm */
    P.skin = 0; P.lift = 0; P.hold = -1;
    P.th = 0.05 / (2.0 * WD);            /* top, cord just taut */
    run(0.5);
    ctrl_probe(0, TS * 0.4f, 6000, 60, 0.06f, PROBE_UNTIL_MOVE);
    run(3.0);
    s = st();
    check("probe winding from the top: moved", s.probe_end == PROBE_MOVED,
          "end=%s deg=%.1f arm=%.2f", ctrl_probe_end_name(s.probe_end), s.probe_deg, P.x_arm);
    ctrl_probe(0, TS * 0.4f, 20000, 330, 0.06f, PROBE_UNTIL_STILL);
    run(12.0);
    s = st();
    check("probe down sweep: still at the bottom, not rise", s.probe_end == PROBE_STILL && P.x_arm > 6.0,
          "end=%s deg=%.1f arm=%.2f", ctrl_probe_end_name(s.probe_end), s.probe_deg, P.x_arm);

    P.th = 3.0 / (2.0 * WD);             /* arm 3 mm down, cord taut */
    run(0.5);
    double x0 = P.x_arm;
    ctrl_probe(0, -TS * 0.4f, 20000, 330, 0.06f, PROBE_UNTIL_STILL);   /* wrong sign: releases */
    run(3.0);
    s = st();
    check("probe with the wrong sign: rise, little released", s.probe_end == PROBE_RISE && x0 - P.x_arm < 0.5,
          "end=%s deg=%.1f arm %.2f -> %.2f", ctrl_probe_end_name(s.probe_end), s.probe_deg, x0, P.x_arm);

    printf("\n%s (%d failed)\n", g_fail ? "FAILED" : "ALL PASSED", g_fail);
    return g_fail ? 1 : 0;
}
