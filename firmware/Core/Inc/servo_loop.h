#ifndef SERVO_LOOP_H
#define SERVO_LOOP_H

#include <stdint.h>

typedef struct {
    /* configuration */
    float kp, ki, kd;            /* on angle error (rad) -> speed command (-1..1) */
    float i_limit;               /* integrator clamp, in speed-command units      */
    float w_full;                /* spool speed at full command, rad/s: velocity  */
                                 /* feed-forward while slewing (0 = none)         */
    float deadband;              /* fraction of full speed below which servo stops */
    float pulse_center_us;       /* 1500                                          */
    float pulse_span_us;         /* 500 -> full speed at 1000 / 2000 us           */
    int   reversed;              /* 1 if +pulse winds the spool negative          */
    float theta_min, theta_max;  /* soft limits, rad                              */
    float hold_tol;              /* |error| inside this: integral action only, rad */
    float stall_speed;           /* |cmd| above this ...                          */
    float stall_motion;          /* ... while progressing slower than this rad/s  */
                                 /*     IN THE COMMANDED DIRECTION (a load past   */
                                 /*     stall drags the spool backwards) ...      */
    float stall_ms;              /* ... for this long = stall                     */
    /* state */
    float target;                /* slewed target actually followed               */
    float goal;                  /* last requested target                         */
    float integ, prev_err;
    float stall_timer_ms;
    float prev_theta;
    int   stalled;
    int   limited;
} servo_loop_t;

void  servo_loop_init(servo_loop_t *s, float theta_now);

void  servo_loop_set_goal(servo_loop_t *s, float goal);

void  servo_loop_hold_here(servo_loop_t *s, float theta_now);


void  servo_loop_freeze(servo_loop_t *s);


float servo_loop_step(servo_loop_t *s, float theta_meas, float dt,
                      float max_rate, int enabled);

typedef struct {
    int32_t turns;
    int     last_raw;
    int     valid;
    float   offset;              /* rad, set by zeroing                         */
} enc_unwrap_t;

float enc_unwrap(enc_unwrap_t *e, int raw12);   /* -> unwrapped angle, rad     */
void  enc_zero(enc_unwrap_t *e, int raw12);     /* define current angle as 0   */

#endif
