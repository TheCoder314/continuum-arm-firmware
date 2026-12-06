#include "servo_loop.h"
#include <stdio.h>
#include <math.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } \
                           else { printf("ok:   " __VA_ARGS__); printf("\n"); } } while (0)

typedef struct { double theta, w_max, deadband, stall; } servo_t;

static double servo_speed(servo_t *m, double pulse, double load, int powered)
{
    double d = (pulse - 1500.0) / 500.0;
    if (!powered) d = 0;
    if (fabs(d) < m->deadband) d = 0;
    else d = (d > 0 ? 1 : -1) * (fabs(d) - m->deadband) / (1 - m->deadband);
    double w = m->w_max * (d - load / m->stall);
    /* gearbox friction: an unpowered or weakly driven servo holds small loads */
    if (d == 0 && fabs(load) < 0.2 * m->stall) w = 0;
    return w;
}

static int raw_of(double th) { double r = fmod(th, 2 * M_PI); if (r < 0) r += 2 * M_PI; return (int)(r / (2 * M_PI) * 4096) & 4095; }

static void setup(servo_loop_t *s, double th0)
{
    s->kp = 12.0f; s->ki = 40.0f; s->kd = 0.02f; s->i_limit = 0.6f; s->w_full = 6.0f; s->deadband = 0.06f;
    s->pulse_center_us = 1500; s->pulse_span_us = 500; s->reversed = 0;
    s->theta_min = -12; s->theta_max = 12;
    s->hold_tol = 0.003f; s->stall_speed = 0.8f; s->stall_motion = 0.05f; s->stall_ms = 300;
    servo_loop_init(s, (float)th0);
}

static double run(servo_loop_t *s, servo_t *m, enc_unwrap_t *e, double goal, double T,
                  double load, int enabled, double *max_err_after)
{
    servo_loop_set_goal(s, (float)goal);
    double dt = 0.002, worst = 0;
    for (int k = 0; k < (int)(T / dt); ++k) {
        float th = enc_unwrap(e, raw_of(m->theta));
        float p = servo_loop_step(s, th, (float)dt, 4.0f, enabled);
        m->theta += servo_speed(m, p, load * m->stall, enabled) * dt;
        if (max_err_after && k * dt > T * 0.6) worst = fmax(worst, fabs(m->theta - s->goal));
    }
    if (max_err_after) *max_err_after = worst;
    return m->theta;
}

int main(void)
{
    double q = 2 * M_PI / 4096, w;
    servo_t m = {0.0, 6.0, 0.06, 1.0}; servo_loop_t s; enc_unwrap_t e = {0};
    setup(&s, 0); enc_zero(&e, raw_of(0));
    run(&s, &m, &e, 9.0, 4.0, 0.0, 1, &w);
    CHECK(fabs(m.theta - 9.0) < 3 * q && w < 3 * q, "move 0 -> 9 rad (1.4 turns): final %.4f rad, err %.1f counts, worst after settling %.1f", m.theta, fabs(m.theta - 9) / q, w / q);
    run(&s, &m, &e, 9.0, 3.0, 0.5, 1, &w);
    CHECK(w < 3 * q && !s.stalled, "hold at 50%% stall load: worst error %.1f counts", w / q);
    run(&s, &m, &e, 9.0, 1.0, 1.3, 1, NULL);
    CHECK(s.stalled, "130%% stall load -> stall fault (back-driven to %.2f rad)", m.theta);
    servo_t m2 = {2.0, 6.0, 0.06, 1.0}; servo_loop_t s2; enc_unwrap_t e2 = {0};
    setup(&s2, 2.0); enc_zero(&e2, raw_of(2.0)); e2.offset -= 2.0f;
    double before = m2.theta;
    run(&s2, &m2, &e2, 5.0, 0.5, 0.5, 0, NULL);
    float p = servo_loop_step(&s2, (float)m2.theta, 0.002f, 4.0f, 0);
    CHECK(p == 1500.0f && m2.theta < before, "disabled: neutral pulse %.0f us and the spool unwinds %.2f -> %.2f rad", p, before, m2.theta);
    servo_loop_set_goal(&s2, 50.0f);
    CHECK(s2.limited && s2.goal == 12.0f, "goal 50 rad clipped to soft limit %.0f", s2.goal);
    enc_unwrap_t e3 = {0}; enc_zero(&e3, raw_of(0)); double th = 0, maxe = 0;
    for (int k = 0; k < 20000; ++k) { th += (k < 10000 ? 1 : -1) * 0.0157; maxe = fmax(maxe, fabs(enc_unwrap(&e3, raw_of(th)) - th)); }
    CHECK(maxe < 2 * q, "unwrap through 25 turns and back: max error %.2f counts", maxe / q);
    printf(fails ? "\n%d FAILED\n" : "\nall servo-loop tests passed\n", fails);
    return fails != 0;
}
