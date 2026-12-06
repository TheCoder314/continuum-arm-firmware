#include "servo_loop.h"
#include <math.h>

#define TWO_PI 6.283185307179586f

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void servo_loop_init(servo_loop_t *s, float theta_now)
{
    s->target = s->goal = theta_now;
    s->integ = s->prev_err = 0.0f;
    s->stall_timer_ms = 0.0f;
    s->prev_theta = theta_now;
    s->stalled = s->limited = 0;
}

void servo_loop_set_goal(servo_loop_t *s, float goal)
{
    float g = clampf(goal, s->theta_min, s->theta_max);
    s->limited = (g != goal);
    s->goal = g;
}

void servo_loop_hold_here(servo_loop_t *s, float theta_now)
{
    s->goal = s->target = clampf(theta_now, s->theta_min, s->theta_max);
    s->integ = 0.0f;
}

void servo_loop_freeze(servo_loop_t *s)
{
    s->goal = s->target;
}

float servo_loop_step(servo_loop_t *s, float theta, float dt, float max_rate, int enabled)
{
    float vel = (theta - s->prev_theta) / dt;
    s->prev_theta = theta;
    if (!enabled) {
        s->target = s->goal = theta;
        s->integ = s->prev_err = 0.0f;
        s->stall_timer_ms = 0.0f;
        return s->pulse_center_us;
    }
    float step = clampf(s->goal - s->target, -max_rate * dt, max_rate * dt);
    s->target += step;

    float err = s->target - theta;
    float der = (err - s->prev_err) / dt;
    s->prev_err = err;
    int in_band = fabsf(err) < s->hold_tol;
    float u = in_band ? 0.0f : s->kp * err + s->kd * der;
    int slewing = fabsf(step) > 1e-7f;
    if (s->w_full > 0.0f) u += (step / dt) / s->w_full;
    float u_try = u + s->integ + s->ki * err * dt;
    if (!slewing && fabsf(u_try) < 1.0f)
        s->integ = clampf(s->integ + s->ki * err * dt, -s->i_limit, s->i_limit);
    u = clampf(u + s->integ, -1.0f, 1.0f);

    if (in_band && fabsf(u) < s->deadband) u = 0.0f;
    else if (fabsf(u) > 1e-4f)
        u = (u > 0 ? 1.0f : -1.0f) * (s->deadband + (1.0f - s->deadband) * fabsf(u));

    float progress = (u > 0 ? vel : -vel);
    if (fabsf(u) > s->stall_speed && progress < s->stall_motion) {
        s->stall_timer_ms += dt * 1000.0f;
        if (s->stall_timer_ms >= s->stall_ms) {
            s->stalled = 1;
            servo_loop_hold_here(s, theta);      
        }
    } else {
        s->stall_timer_ms = 0.0f;
    }
    if (s->reversed) u = -u;
    return s->pulse_center_us + u * s->pulse_span_us;
}

float enc_unwrap(enc_unwrap_t *e, int raw)
{
    if (!e->valid) { e->last_raw = raw; e->turns = 0; e->valid = 1; }
    int d = raw - e->last_raw;
    if (d > 2048) e->turns--;            /* wrapped 4095 -> 0 going backwards */
    else if (d < -2048) e->turns++;      /* wrapped forwards                  */
    e->last_raw = raw;
    return (e->turns + raw / 4096.0f) * TWO_PI - e->offset;
}

void enc_zero(enc_unwrap_t *e, int raw)
{
    e->valid = 0;
    e->offset = 0.0f;
    e->offset = enc_unwrap(e, raw);
}
