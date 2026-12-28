/* app.c -- EE407 Ball and Hoop firmware: 1 kHz control loop, serial protocol, telemetry.
 *
 * All controllers run here. The PC only sends the ball angle (from the camera) and
 * parameter changes, and records the telemetry. The protocol is in PROTOCOL.md.
 */
#include "app.h"
#include "app_config.h"
#include "console.h"
#include "as5600.h"
#include "encoder.h"
#include "motor.h"
#include "timebase.h"
#include "main.h"
#include <math.h>
#include <string.h>

/* ================================================================== */
/*  Modes and flags                                                    */
/* ================================================================== */
enum { M_OFF = 0, M_DUTY, M_SPEED, M_C1, M_C2, M_C3, M_SINE, M_COUNT };
#define F_MEAS_TIMEOUT  (1u << 0)
#define F_HB_TIMEOUT    (1u << 1)
#define F_SENSOR        (1u << 2)
#define F_OVERSPEED     (1u << 3)
#define F_BALL_VALID    (1u << 4)
#define F_PRED          (1u << 5)
#define F_SAT           (1u << 6)
#define F_PULSE         (1u << 7)
#define F_DIST          (1u << 8)

/* ================================================================== */
/*  Parameters (written by the main loop, read by the ISR)             */
/* ================================================================== */
typedef struct {
    float duty, wref;                       /* open-loop duty, speed reference */
    float kp, ti, ff, wf_hz, wmax, amax;    /* inner loop */
    float kv, kth, k1, k2, k3, k4;          /* outer loops */
    float lp, xd;                           /* predictor latency, extra delay (s) */
    float pred;                             /* 0/1 */
    float qz;                               /* quiet zone: ball swing (rad) below which the ball gains fade out */
    float hd;                               /* hold: hoop is held once the swing is below hd (released above 2 hd), 0 = off */
    float amp, freq;                        /* sine test */
    float mb, mc, me;                       /* model */
    float dir;                              /* +1/-1 sensor direction */
    float cpr;                              /* encoder counts per hoop turn */
} params_t;

static volatile params_t P = {
    0.0f, 0.0f,
    DEF_KP, DEF_TI, DEF_FF, DEF_WF_HZ, DEF_WMAX, DEF_AMAX,
    DEF_KV, DEF_KTH, DEF_K1, DEF_K2, DEF_K3, DEF_K4,
    DEF_LPRED, 0.0f, 0.0f,
    DEF_QZ, DEF_HD,
    3.0f, 1.0f,
    DEF_MB, DEF_MC, DEF_ME,
    1.0f, DEF_CPR,
};

typedef struct { const char *name; volatile float *p; float lo, hi; } pdesc_t;
static const pdesc_t PD[] = {
    {"duty", &P.duty, -0.95f, 0.95f}, {"wref", &P.wref, -20.0f, 20.0f},
    {"kp", &P.kp, 0.0f, 1.0f},        {"ti", &P.ti, 0.0f, 10.0f},
    {"ff", &P.ff, 0.0f, 0.2f},        {"wf", &P.wf_hz, 1.0f, 200.0f},
    {"wmax", &P.wmax, 0.5f, 20.0f},   {"amax", &P.amax, 1.0f, 2000.0f},
    {"kv", &P.kv, -100.0f, 100.0f},   {"kth", &P.kth, -100.0f, 100.0f},
    {"k1", &P.k1, -500.0f, 500.0f},   {"k2", &P.k2, -500.0f, 500.0f},
    {"k3", &P.k3, -500.0f, 500.0f},   {"k4", &P.k4, -500.0f, 500.0f},
    {"lp", &P.lp, 0.0f, 0.5f},        {"xd", &P.xd, 0.0f, 0.4f},
    {"pred", &P.pred, 0.0f, 1.0f},     {"qz", &P.qz, 0.0f, 0.5f},
    {"hd", &P.hd, 0.0f, 0.3f},
    {"amp", &P.amp, 0.0f, 15.0f},     {"freq", &P.freq, 0.05f, 10.0f},
    {"mb", &P.mb, 0.0f, 10.0f},       {"mc", &P.mc, 1.0f, 500.0f},
    {"me", &P.me, 0.0f, 2.0f},        {"dir", &P.dir, -1.0f, 1.0f},
    {"cpr", &P.cpr, 40.0f, 100000.0f},
};
#define NPD (sizeof(PD) / sizeof(PD[0]))

/* derived values, computed in the main loop */
static volatile float alpha_w = 0.22f;          /* speed filter coefficient */
static volatile float phi11 = 1, phi12 = 0, phi21 = 0, phi22 = 1;   /* predictor transition over lp */
static volatile uint32_t lp_ms = 70, xd_ms = 0;

/* ================================================================== */
/*  ISR state                                                          */
/* ================================================================== */
static volatile uint8_t  mode = M_OFF;
static volatile uint32_t flags;
static volatile uint32_t tick;
static volatile uint32_t hb_tick, meas_tick;

#if USE_ENCODER
static uint32_t still_ms, fight_ms;
#else
static uint16_t raw_prev;
static int32_t  turns;
static uint32_t sensor_fail;
#endif
static float    theta0;
static volatile float theta, w_f, wref_out, duty_out;
static volatile int   zero_req = 1;

static float pi_int, wref_rl, w_int3, u3, ball_g = 1.0f; static int hold_on;
static float t_sine;
static volatile float pulse_amp; static volatile uint32_t pulse_end;
static volatile float dist_amp; static volatile uint32_t dist_end;   /* disturbance added to the motor duty */

/* hoop history and linear model (for the predictor) */
static float w_hist[HIST_N], xm_psi[HIST_N], xm_z[HIST_N];
static float xm1, xm2;
static float oe1, oe2;   /* observer of the model error at the measurement time t - L */
#define OBS_K1 0.91f   /* fixed observer gains: error poles about 0.3 per frame for omega_n 7..12 rad/s */
#define OBS_K2 13.2f

/* ball measurement path: PC -> queue -> (extra delay) -> estimator */
typedef struct { uint32_t t; float psi; uint16_t id; uint8_t valid; } meas_t;
#define MQ_N 32u
static volatile meas_t mq[MQ_N];
static volatile uint32_t mq_head, mq_tail;
static float psi_last, dpsi_f; static uint32_t t_last_meas; static int have_last;
static volatile float psi_meas, psi_hat, dpsi_hat;
static volatile uint16_t meas_id;

/* telemetry snapshots */
typedef struct {
    uint32_t t; int32_t th, w, wr, du, pm, ph, dph; uint8_t mode; uint16_t flags, id;
} snap_t;
#define SQ_N 64u
static volatile snap_t sq[SQ_N];
static volatile uint32_t sq_head, sq_tail;
static volatile uint8_t tlm_on = 1;

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

static void stop_all(uint32_t why)
{
    dist_end = pulse_end = tick;
    mode = M_OFF;
    flags |= why;
    motor_set(0.0f);
    motor_enable(0);
}

static void reset_loops(void)
{
    pi_int = 0.0f; wref_rl = w_f; w_int3 = w_f; u3 = 0.0f; hold_on = 0; t_sine = 0.0f;
}

/* ================================================================== */
/*  1 kHz control tick (TIM1)                                          */
/* ================================================================== */
static void ctrl_tick(void)
{
    tick++;
    const uint32_t k = tick & (HIST_N - 1u);

    /* ---- hoop angle and speed ---- */
#if USE_ENCODER
    {
        static int32_t c0;
        int32_t c = encoder_count();
        float th = P.dir * (float)c * (TWO_PI_F / P.cpr);
        if (zero_req) { theta0 = th; theta = 0.0f; w_f = 0.0f; zero_req = 0; }
        float th_new = th - theta0;
        float w_raw = P.dir * encoder_speed() * (TWO_PI_F / P.cpr);
        theta = th_new;
        w_f += alpha_w * (w_raw - w_f);
        /* a dead encoder or a wrong sign would make the speed loop run away: stop on both.
           duty_out is the duty of the previous tick */
        still_ms = (mode != M_OFF && c == c0 && fabsf(duty_out) > 0.25f) ? still_ms + 1u : 0u;
        fight_ms = (mode >= M_SPEED && fabsf(duty_out) >= DUTY_MAX && fabsf(w_f) > 5.0f && duty_out * w_f < 0.0f)
                 ? fight_ms + 1u : 0u;
        c0 = c;
        if (still_ms > SENS_FAULT_MS || fight_ms > SENS_FAULT_MS) { still_ms = fight_ms = 0; stop_all(F_SENSOR); }
    }
#else
    uint16_t raw;
    if (as5600_read_raw(&raw)) {
        sensor_fail = 0;
        int32_t d = (int32_t)raw - (int32_t)raw_prev;
        if (d >  2048) turns--;
        if (d < -2048) turns++;
        raw_prev = raw;
        float th = P.dir * ((float)turns * TWO_PI_F + (float)raw * (TWO_PI_F / AS5600_CPR));
        if (zero_req) { theta0 = th; theta = 0.0f; w_f = 0.0f; zero_req = 0; }
        float th_new = th - theta0;
        float w_raw = (th_new - theta) * (float)CTRL_HZ;
        theta = th_new;
        w_f += alpha_w * (w_raw - w_f);
    } else if (++sensor_fail > 20u && mode != M_OFF) {
        stop_all(F_SENSOR);
    }
#endif

    /* ---- linear ball model driven by the hoop speed ---- */
    {
        float dpsi = xm2 + P.me * w_f;
        float dz   = -P.mc * xm1 - P.mb * xm2 + P.mb * (1.0f - P.me) * w_f;
        xm1 += CTRL_DT * dpsi;
        xm2 += CTRL_DT * dz;
        w_hist[k] = w_f; xm_psi[k] = xm1; xm_z[k] = xm2;
        /* the model error has no input: it is a free, lightly damped oscillator */
        float oz = oe2;
        oe2 += CTRL_DT * (-P.mc * oe1 - P.mb * oe2);
        oe1 += CTRL_DT * oz;
    }

    /* ---- ball measurements whose (extra) delay has passed ---- */
    while (mq_tail != mq_head) {
        volatile meas_t *m = &mq[mq_tail];
        if ((tick - m->t) < xd_ms) break;
        if (m->valid) {
            float ps = m->psi;
            psi_last = ps; t_last_meas = tick; have_last = 1;
            psi_meas = ps;
            /* psi_dot is not differentiated from camera frames: the observer corrects the
               model error with each frame, and psi_dot comes from the corrected model */
            uint32_t j = (lp_ms < HIST_N) ? ((tick - lp_ms) & (HIST_N - 1u)) : k;
            float r = (ps - xm_psi[j]) - oe1;
            oe1 += OBS_K1 * r; oe2 += OBS_K2 * r;
            dpsi_f = xm_z[j] + oe2 + P.me * w_hist[j];          /* psi_dot at the measurement time */
            float ph = ps, dph = dpsi_f;
            if (P.pred > 0.5f && lp_ms > 0u && lp_ms < HIST_N) {
                float z = xm2 + phi21 * oe1 + phi22 * oe2;
                ph  = xm1 + phi11 * oe1 + phi12 * oe2;
                dph = z + P.me * w_f;
                flags |= F_PRED;
            } else {
                flags &= ~F_PRED;
            }
            psi_hat = ph; dpsi_hat = dph;
            /* swing amplitude^2 from position and speed; the ball gains fade out near rest, where the
               coarse encoder and the gear friction would otherwise keep a small oscillation alive */
            float a2 = ph * ph + dph * dph / P.mc, q2 = P.qz * P.qz;
            ball_g = (q2 > 0.0f) ? a2 / (a2 + q2) : 1.0f;
            /* C2 and C3 also bring the hoop back, so they hold only near theta = 0 */
            if (P.hd <= 0.0f) hold_on = 0;
            else if (hold_on) hold_on = (a2 < 4.0f * P.hd * P.hd);
            else hold_on = (a2 < P.hd * P.hd) && (mode == M_C1 || fabsf(theta) < HOLD_THETA);
            if (mode == M_C3) u3 = -(P.k1 * theta + P.k2 * w_f + ball_g * (P.k3 * ph + P.k4 * dph));
            meas_tick = tick;
            flags |= F_BALL_VALID;
        } else {
            flags &= ~F_BALL_VALID;
        }
        meas_id = m->id;
        mq_tail = (mq_tail + 1u) & (MQ_N - 1u);
    }

    /* ---- safety ---- */
    if (mode != M_OFF) {
        if ((tick - hb_tick) > HB_TIMEOUT_MS) stop_all(F_HB_TIMEOUT);
        if ((mode == M_C1 || mode == M_C2 || mode == M_C3) && (tick - meas_tick) > MEAS_TIMEOUT_MS)
            stop_all(F_MEAS_TIMEOUT);
        if (fabsf(w_f) > 25.0f) stop_all(F_OVERSPEED);
    }

    /* ---- controllers ---- */
    float duty = 0.0f, wr = 0.0f;
    switch (mode) {
    case M_DUTY:  duty = P.duty; break;
    case M_SPEED: wr = P.wref; break;
    case M_C1:    wr = -P.kv * ball_g * psi_hat; break;
    case M_C2:    wr = -P.kv * ball_g * psi_hat - P.kth * theta; break;
    case M_C3:    w_int3 = clampf(w_int3 + u3 * CTRL_DT, -P.wmax, P.wmax); wr = w_int3; break;
    case M_SINE:  t_sine += CTRL_DT; wr = P.amp * sinf(TWO_PI_F * P.freq * t_sine); break;
    default: break;
    }
    if (hold_on && (mode == M_C1 || mode == M_C2 || mode == M_C3)) { wr = 0.0f; w_int3 = 0.0f; }
    if (mode >= M_SPEED) {
        if ((int32_t)(pulse_end - tick) > 0) { wr += pulse_amp; flags |= F_PULSE; } else flags &= ~F_PULSE;
        wr = clampf(wr, -P.wmax, P.wmax);
        float dmax = P.amax * CTRL_DT;
        wref_rl += clampf(wr - wref_rl, -dmax, dmax);
        float err = wref_rl - w_f;
        float u = P.ff * wref_rl + P.kp * (err + (P.ti >= 0.001f ? pi_int / P.ti : 0.0f));   /* ti = 0: P only */
        if (fabsf(u) < DUTY_MAX || (u * err) < 0.0f) pi_int += err * CTRL_DT;   /* anti-windup */
        duty = u;
        wr = wref_rl;
    }
    /* disturbance test: enters after the controller, like a change of the supply voltage.
       The telemetry keeps the controller output, not the sum. */
    float u_ctl = clampf(duty, -DUTY_MAX, DUTY_MAX);
    if (mode != M_OFF && (int32_t)(dist_end - tick) > 0) { duty = u_ctl + dist_amp; flags |= F_DIST; } else flags &= ~F_DIST;
    if (fabsf(duty) >= DUTY_MAX) flags |= F_SAT; else flags &= ~F_SAT;
    if (mode != M_OFF) { motor_enable(1); motor_set(duty); } else { motor_set(0.0f); motor_enable(0); duty = 0.0f; }
    wref_out = wr; duty_out = clampf(duty, -DUTY_MAX, DUTY_MAX);   /* applied duty, for the sensor check */

    /* ---- telemetry snapshot ---- */
    if (tlm_on && (tick % TLM_DIV) == 0u) {
        uint32_t n = (sq_head + 1u) & (SQ_N - 1u);
        if (n != sq_tail) {
            volatile snap_t *s = &sq[sq_head];
            s->t = tick;
            s->th = (int32_t)lrintf(theta * 1000.0f);
            s->w = (int32_t)lrintf(w_f * 1000.0f);
            s->wr = (int32_t)lrintf(wref_out * 1000.0f);
            s->du = (int32_t)lrintf(u_ctl * 1000.0f);
            s->pm = (int32_t)lrintf(psi_meas * 1000.0f);
            s->ph = (int32_t)lrintf(psi_hat * 1000.0f);
            s->dph = (int32_t)lrintf(dpsi_hat * 1000.0f);
            s->mode = mode; s->flags = (uint16_t)flags; s->id = meas_id;
            sq_head = n;
        }
    }
    if ((tick & 511u) == 0u) GPIOC->ODR ^= (1u << 13);
}

static void ctrl_timer_start(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    TIM1->CR1  = 0;
    TIM1->PSC  = (SystemCoreClock / 1000000u) - 1u;
    TIM1->ARR  = (1000000u / CTRL_HZ) - 1u;
    TIM1->EGR  = TIM_EGR_UG;
    TIM1->SR   = 0;
    TIM1->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM1_UP_IRQn, 2);
    NVIC_EnableIRQ(TIM1_UP_IRQn);
    TIM1->CR1  = TIM_CR1_CEN;
}

void TIM1_UP_IRQHandler(void)
{
    if (TIM1->SR & TIM_SR_UIF) { TIM1->SR = ~TIM_SR_UIF; ctrl_tick(); }
}

/* ================================================================== */
/*  Derived values                                                     */
/* ================================================================== */
static void update_derived(void)
{
    float a = 1.0f - expf(-TWO_PI_F * P.wf_hz * CTRL_DT);
    uint32_t L = (uint32_t)lrintf(P.lp * (float)CTRL_HZ);
    if (L >= HIST_N) L = HIST_N - 1u;
    /* Phi = (I + dt A)^L, A = [0 1; -C -B]  (same Euler step as the model) */
    float p11 = 1, p12 = 0, p21 = 0, p22 = 1;
    const float a11 = 1.0f, a12 = CTRL_DT, a21 = -P.mc * CTRL_DT, a22 = 1.0f - P.mb * CTRL_DT;
    for (uint32_t i = 0; i < L; i++) {
        float n11 = a11 * p11 + a12 * p21, n12 = a11 * p12 + a12 * p22;
        float n21 = a21 * p11 + a22 * p21, n22 = a21 * p12 + a22 * p22;
        p11 = n11; p12 = n12; p21 = n21; p22 = n22;
    }
    __disable_irq();
    alpha_w = a; phi11 = p11; phi12 = p12; phi21 = p21; phi22 = p22;
    lp_ms = L; xd_ms = (uint32_t)lrintf(P.xd * (float)CTRL_HZ);
    __enable_irq();
}

/* ================================================================== */
/*  Command parser                                                     */
/* ================================================================== */
static bool parse_float(const char *s, float *out)
{
    if (!s || !*s) return false;
    float sign = 1.0f, v = 0.0f, scale = 0.1f;
    bool digits = false;
    if (*s == '-') { sign = -1.0f; s++; } else if (*s == '+') s++;
    while (*s >= '0' && *s <= '9') { v = v * 10.0f + (float)(*s - '0'); s++; digits = true; }
    if (*s == '.') { s++; while (*s >= '0' && *s <= '9') { v += (float)(*s - '0') * scale; scale *= 0.1f; s++; digits = true; } }
    if (*s == 'e' || *s == 'E') {
        s++; int es = 1, e = 0;
        if (*s == '-') { es = -1; s++; } else if (*s == '+') s++;
        while (*s >= '0' && *s <= '9') { e = e * 10 + (*s - '0'); s++; }
        while (e--) v = (es > 0) ? v * 10.0f : v * 0.1f;
    }
    if (!digits || *s) return false;
    *out = sign * v;
    return true;
}

static int split(char *s, char *tok[], int max)
{
    int n = 0;
    while (*s && n < max) {
        while (*s == ' ') s++;
        if (!*s) break;
        tok[n++] = s;
        while (*s && *s != ' ') s++;
        if (*s) *s++ = 0;
    }
    return n;
}

static void dump_params(void)
{
    console_write("P");
    for (uint32_t i = 0; i < NPD; i++) console_printf(" %s=%.4f", PD[i].name, (double)*PD[i].p);
    console_printf(" inv=%d\n", motor_get_invert());
}

static void info(void)
{
#if USE_ENCODER
    unsigned ab = encoder_pins();
    console_printf("I fw=%s encoder count=%d a=%u b=%u mode=%u flags=%x\n", FW_VERSION,
                   (int)encoder_count(), ab >> 1, ab & 1u, mode, flags);
#else
    /* the 1 kHz interrupt also uses the bit-bang bus: hold it off for these reads (< 1 ms) */
    NVIC_DisableIRQ(TIM1_UP_IRQn);
    bool ok = as5600_present();
    unsigned st = ok ? as5600_status() : 0u, agc = ok ? as5600_agc() : 0u, mag = ok ? as5600_magnitude() : 0u;
    NVIC_EnableIRQ(TIM1_UP_IRQn);
    console_printf("I fw=%s as5600=%s status=%x agc=%u mag=%u errs=%u mode=%u flags=%x\n", FW_VERSION,
                   ok ? "ok" : "missing", st, agc, mag, as5600_errors(), mode, flags);
#endif
}

static void set_mode(int m)
{
    if (m < 0 || m >= M_COUNT) { console_write("E mode\n"); return; }
    __disable_irq();
    flags &= ~(F_MEAS_TIMEOUT | F_HB_TIMEOUT | F_SENSOR | F_OVERSPEED);
    reset_loops();
    if (m == M_OFF) dist_end = pulse_end = tick;
    if (m == M_C1 || m == M_C2 || m == M_C3) meas_tick = tick;   /* grace period */
    mode = (uint8_t)m;
    __enable_irq();
    console_printf("OK m %d\n", m);
}

/* +duty must turn the hoop toward +theta; fixes the motor sign if not */
static void calibrate(void)
{
    set_mode(M_OFF);
    HAL_Delay(200);
    float th0 = theta;
    P.duty = 0.3f;
    set_mode(M_DUTY);
    for (int i = 0; i < 30; i++) { hb_tick = tick; HAL_Delay(10); }
    float dth = theta - th0;
    set_mode(M_OFF);
    P.duty = 0.0f;
    if (fabsf(dth) < 0.05f) { console_printf("E cal no motion dtheta=%.3f\n", (double)dth); return; }
    if (dth < 0.0f) motor_set_invert(!motor_get_invert());
    console_printf("I cal dtheta=%.3f inv=%d\n", (double)dth, motor_get_invert());
}

#if USE_ENCODER
/* "cap": logs the A/B edges with DWT time stamps for up to 250 ms (diagnosis of the encoder phase) */
static uint32_t cap_buf[400];                  /* bits 31..2: cycles since the start, bits 1..0: A, B */
static void capture(void)
{
    uint32_t n = 0, t0 = tb_cycles(), t = 0, lim = tb_us_to_cycles(250000u);
    unsigned p = encoder_pins();
    cap_buf[n++] = p;
    while (n < 400u && (t = tb_cycles() - t0) < lim) {
        unsigned q = encoder_pins();
        if (q != p) { cap_buf[n++] = (t & ~3u) | q; p = q; }
    }
    console_printf("CAP %u\n", (unsigned)n);
    for (uint32_t i = 0; i < n; i++) {
        console_printf("K %u %u\n", (unsigned)((cap_buf[i] & ~3u) / 72u), (unsigned)(cap_buf[i] & 3u));
        if ((i & 7u) == 7u) HAL_Delay(3);      /* let the UART buffer drain */
    }
    console_write("CAPEND\n");
}
#endif

static void handle(char *line)
{
    char *t[6];
    int n = split(line, t, 6);
    if (n == 0) return;
    hb_tick = tick;

    if (!strcmp(t[0], "p") && n >= 2) {                    /* ball measurement */
        uint32_t h = mq_head, nx = (h + 1u) & (MQ_N - 1u);
        if (nx == mq_tail) return;
        float v = 0.0f, id = 0.0f;
        bool ok = parse_float(t[1], &v);
        if (n >= 3) parse_float(t[2], &id);
        mq[h].t = tick; mq[h].psi = v; mq[h].valid = ok ? 1u : 0u; mq[h].id = (uint16_t)id;
        mq_head = nx;
        return;
    }
    if (!strcmp(t[0], "hb")) return;
    if (!strcmp(t[0], "x"))  { set_mode(M_OFF); return; }
    if (!strcmp(t[0], "m") && n >= 2) { float v; if (parse_float(t[1], &v)) set_mode((int)v); return; }
    if (!strcmp(t[0], "z"))  { zero_req = 1; xm1 = xm2 = 0.0f; oe1 = oe2 = 0.0f; console_write("OK z\n"); return; }
    if (!strcmp(t[0], "?"))  { dump_params(); return; }
    if (!strcmp(t[0], "i"))  { info(); return; }
#if USE_ENCODER
    if (!strcmp(t[0], "cap")) { capture(); return; }
#endif
    if (!strcmp(t[0], "cal")) { calibrate(); return; }
    if (!strcmp(t[0], "t") && n >= 2) { tlm_on = (t[1][0] == '1'); console_write("OK t\n"); return; }
    if (!strcmp(t[0], "pulse") && n >= 3) {
        float a, d;
        if (parse_float(t[1], &a) && parse_float(t[2], &d)) {
            __disable_irq(); pulse_amp = a; pulse_end = tick + (uint32_t)lrintf(d * 1000.0f); __enable_irq();
            console_write("OK pulse\n");
        }
        return;
    }
    if (!strcmp(t[0], "dist") && n >= 3) {
        float a, d;
        if (parse_float(t[1], &a) && parse_float(t[2], &d)) {
            __disable_irq(); dist_amp = clampf(a, -0.4f, 0.4f); dist_end = tick + (uint32_t)lrintf(clampf(d, 0.0f, 20.0f) * 1000.0f); __enable_irq();
            console_write("OK dist\n");
        }
        return;
    }
    if (!strcmp(t[0], "s") && n >= 3) {
        float v;
        if (!parse_float(t[2], &v)) { console_write("E value\n"); return; }
        if (!strcmp(t[1], "inv")) { motor_set_invert(v > 0.5f); console_printf("OK s inv %d\n", motor_get_invert()); return; }
        for (uint32_t i = 0; i < NPD; i++) {
            if (!strcmp(t[1], PD[i].name)) {
                *PD[i].p = clampf(v, PD[i].lo, PD[i].hi);
                if (!strcmp(t[1], "dir")) { P.dir = (v < 0.0f) ? -1.0f : 1.0f; zero_req = 1; }
                if (!strcmp(t[1], "cpr")) zero_req = 1;
                update_derived();
                console_printf("OK s %s %.4f\n", PD[i].name, (double)*PD[i].p);
                return;
            }
        }
        console_write("E name\n");
        return;
    }
    console_write("E cmd\n");
}

/* ================================================================== */
/*  init / loop                                                        */
/* ================================================================== */
void app_init(void)
{
    HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);       /* PB6/PB7 EXTI left over from the .ioc: not used */
    tb_init();
    console_init(UART_BAUD);
    motor_init();
#if USE_ENCODER
    encoder_init();
#else
    as5600_init();
    as5600_read_raw(&raw_prev);
#endif
    update_derived();
    console_printf("\nI boot %s\n", FW_VERSION);
    info();
    ctrl_timer_start();
}

void app_loop(void)
{
    static char line[96];
    if (console_readline(line, sizeof(line))) handle(line);

    while (sq_tail != sq_head) {
        volatile snap_t *s = &sq[sq_tail];
        console_printf("T %u %d %d %d %d %d %d %d %u %u %u\n", s->t, s->th, s->w, s->wr, s->du,
                       s->pm, s->ph, s->dph, s->mode, s->flags, s->id);
        sq_tail = (sq_tail + 1u) & (SQ_N - 1u);
    }
}
