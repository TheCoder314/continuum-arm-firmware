#include "arm_task.h"
#include "arm_hal.h"
#include "arm_config.h"
#include "arm_sensors.h"
#include <math.h>
#include <string.h>

static const int   ENC_SIGN[ARM_N_WINCH] = ARM_ENC_SIGN;
static const int   SERVO_REV[ARM_N_WINCH] = ARM_SERVO_REVERSED;
#define ENC_LOST_TICKS 100      

static void bus_result(arm_t *a, int bus, int err)
{
    if (!err) { a->bus_fail[bus] = 0; return; }
    if (++a->bus_fail[bus] >= ARM_I2C_FAILS_RECOVER) {
        hal_i2c_recover(bus);
        a->sticky |= ARM_F_I2C_BUS;
        a->bus_fail[bus] = 0;
    }
}

static void imu_bringup(arm_t *a, int i)
{
    int err = mpu6050_init(ARM_BUS_IMU, ARM_IMU_MUX_CH(i));
    bus_result(a, ARM_BUS_IMU, err);
    a->imu_up[i] = !err;
#if ARM_USE_MAG
    a->mag_up[i] = !hmc5883l_init(ARM_BUS_IMU, ARM_IMU_MUX_CH(i));
#endif
}

void arm_init(arm_t *a)
{
    memset(a, 0, sizeof *a);
    arm_parser_init(&a->parser);
    hal_servo_power(0);
    for (int i = 0; i < ARM_N_WINCH; ++i) {
        servo_loop_t *s = &a->loop[i];
        s->kp = ARM_KP; s->ki = ARM_KI; s->kd = ARM_KD; s->i_limit = ARM_I_LIMIT;
        s->w_full = ARM_W_FULL; s->deadband = ARM_DEADBAND;
        s->pulse_center_us = 1500.0f; s->pulse_span_us = 500.0f;
        s->reversed = SERVO_REV[i];
        s->theta_min = -ARM_THETA_LIMIT_RAD; s->theta_max = ARM_THETA_LIMIT_RAD;
        s->hold_tol = ARM_HOLD_TOL; s->stall_speed = ARM_STALL_SPEED;
        s->stall_motion = ARM_STALL_MOTION; s->stall_ms = ARM_STALL_MS;
        hal_servo_pulse_us(i, 1500.0f);

        if (as5600_check(ARM_BUS_ENC, ARM_ENC_MUX_CH(i)) == 0 &&
            as5600_read(ARM_BUS_ENC, ARM_ENC_MUX_CH(i), &raw) == 0) {
            enc_zero(&a->enc[i], raw);
        } else {
            a->enc_lost[i] = 1;
        }
        a->theta[i] = 0.0f;
        servo_loop_init(s, 0.0f);
    }
    for (int i = 0; i < ARM_N_IMU; ++i) imu_bringup(a, i);
    a->tension = a->tof = NAN;
}

static void handle_command(arm_t *a, const arm_command_t *c)
{
    if (c->flags & ARM_CMD_ESTOP) a->estop = 1;
    if (c->flags & ARM_CMD_CLEAR_FAULT) {
        a->sticky = 0;
        for (int i = 0; i < ARM_N_WINCH; ++i) a->loop[i].stalled = 0;
        if (!(c->flags & ARM_CMD_ARM)) a->estop = 0;    
    }
    a->cmd = *c;
    a->have_cmd = 1;
    a->last_cmd_us = hal_micros();
    a->cmds_ok++;
}

static void read_uart(arm_t *a)
{
    uint8_t b;
    int budget = 512;                     
    while (budget-- && hal_uart_rx(&b)) {
        if (arm_parser_feed(&a->parser, b) == ARM_MSG_COMMAND) {
            uint8_t len; uint16_t seq; arm_command_t c;
            const uint8_t *p = arm_parser_payload(&a->parser, &len, &seq);
            if (arm_decode_command(p, len, &c) == 0) handle_command(a, &c);
        }
    }
}

static void read_encoders(arm_t *a)
{
    for (int i = 0; i < ARM_N_WINCH; ++i) {
        if (a->enc_lost[i]) continue;
        int raw, err = as5600_read(ARM_BUS_ENC, ARM_ENC_MUX_CH(i), &raw);
        bus_result(a, ARM_BUS_ENC, err);
        if (err) {
            if (++a->enc_fail[i] >= ENC_LOST_TICKS) a->enc_lost[i] = 1;
            continue;
        }
        a->enc_fail[i] = 0;
        a->theta[i] = ENC_SIGN[i] * enc_unwrap(&a->enc[i], raw);
    }
}

static void run_winches(arm_t *a, float dt)
{
    uint32_t now = hal_micros();
    int fresh = a->have_cmd && (uint32_t)(now - a->last_cmd_us) < ARM_CMD_TIMEOUT_MS * 1000u;
    a->watchdog = a->have_cmd && !fresh;

    int stalled = 0;
    for (int i = 0; i < ARM_N_WINCH; ++i) stalled |= a->loop[i].stalled;
    if (stalled) a->sticky |= ARM_F_STALL;

    int was_armed = a->armed, was_tracking = a->tracking;
    if (a->estop) a->armed = 0;
    else if (fresh) a->armed = (a->cmd.flags & ARM_CMD_ARM) != 0;
    /* stale: keep the arm state -> an armed arm HOLDS rather than going slack */
    a->tracking = a->armed && fresh && (a->cmd.flags & ARM_CMD_TRACK) && !(a->sticky & ARM_F_STALL);

    hal_servo_power(a->armed);
    float rate = a->cmd.max_rate > 0.0f ? a->cmd.max_rate : ARM_DEFAULT_RATE;
    int limited = 0;
    for (int i = 0; i < ARM_N_WINCH; ++i) {
        servo_loop_t *s = &a->loop[i];
        if (a->armed && !was_armed) servo_loop_init(s, a->theta[i]);      
        if (a->tracking) servo_loop_set_goal(s, a->cmd.target_rad[i]);
        else if (was_tracking) servo_loop_freeze(s);    
        int en = a->armed && !a->enc_lost[i] && a->enc_fail[i] == 0;
        float us = servo_loop_step(s, a->theta[i], dt, rate, en);
        hal_servo_pulse_us(i, en ? us : 1500.0f);
        limited |= s->limited && a->tracking;
    }
    a->sticky = (uint16_t)(a->sticky & ~ARM_F_LIMIT) | (limited ? ARM_F_LIMIT : 0);
}

static void read_imu(arm_t *a, int i)
{
    if (!a->imu_up[i]) {
        if (a->tick % ARM_TICK_HZ < ARM_N_IMU) imu_bringup(a, i);     
        return;
    }
    float g[3], f[3];
    int err = mpu6050_read(ARM_BUS_IMU, ARM_IMU_MUX_CH(i), g, f);
    bus_result(a, ARM_BUS_IMU, err);
    if (err) return;
    for (int k = 0; k < 3; ++k) { a->gsum[i][k] += g[k]; a->asum[i][k] += f[k]; }
    a->nimu[i]++;
#if ARM_USE_MAG
    if (a->mag_up[i] && a->tick % (3 * ARM_N_IMU) < ARM_N_IMU)       /* ~55 Hz; sensor 75 */
        hmc5883l_read(ARM_BUS_IMU, ARM_IMU_MUX_CH(i), a->mag[i]);
#endif
}

static void send_frame(arm_t *a)
{
    arm_sensors_t m;
    memset(&m, 0, sizeof m);
    m.t_us = hal_micros();
    uint16_t faults = a->sticky;
    for (int i = 0; i < ARM_N_WINCH; ++i) {
        m.winch_rad[i] = a->theta[i];
        if (a->enc_lost[i] || a->enc_fail[i]) faults |= ARM_F_ENCODER;
    }

    for (int i = 0; i < ARM_N_IMU; ++i) {
        if (a->nimu[i] == 0) { faults |= (uint16_t)(ARM_F_IMU0 << i); continue; }
        for (int k = 0; k < 3; ++k) {
            m.gyro[i][k] = a->gsum[i][k] / a->nimu[i];
            m.accel[i][k] = a->asum[i][k] / a->nimu[i];
            m.mag[i][k] = a->mag[i][k];
        }
    }
    if (a->nbase) for (int k = 0; k < 3; ++k) { m.base_gyro[k] = a->bg[k] / a->nbase; m.base_accel[k] = a->ba[k] / a->nbase; }
    else faults |= ARM_F_BASE_IMU;
    m.tof_m = a->tof;
    m.tension_n = a->tension;
    if (ARM_LOADCELL_SCALE != 0.0f && isnan(a->tension)) faults |= ARM_F_LOADCELL;
    m.faults = faults;
    m.status = (a->armed ? ARM_ST_ARMED : 0) | (a->tracking ? ARM_ST_TRACKING : 0)
             | (a->watchdog ? ARM_ST_WATCHDOG : 0) | (a->estop ? ARM_ST_ESTOP : 0);

    static uint8_t out[ARM_SENSORS_LEN + ARM_FRAME_OVERHEAD];  
    size_t n = arm_encode_sensors(&m, a->tx_seq++, out, sizeof out);
    if (n && hal_uart_tx(out, (uint16_t)n) == 0) a->frames_sent++;
    else a->frames_dropped++;

    memset(a->gsum, 0, sizeof a->gsum); memset(a->asum, 0, sizeof a->asum);
    memset(a->nimu, 0, sizeof a->nimu);
    memset(a->bg, 0, sizeof a->bg); memset(a->ba, 0, sizeof a->ba); a->nbase = 0;
}

void arm_tick(arm_t *a)
{
    const float dt = 1.0f / ARM_TICK_HZ;
    a->tick++;
    read_uart(a);
    read_encoders(a);
    run_winches(a, dt);
    read_imu(a, (int)(a->tick % ARM_N_IMU));

    float g[3], f[3];
    if (hal_base_imu(g, f) == 0) {
        for (int k = 0; k < 3; ++k) { a->bg[k] += g[k]; a->ba[k] += f[k]; }
        a->nbase++;
    }
    int32_t raw;
    if (ARM_LOADCELL_SCALE != 0.0f && hal_hx711_poll(&raw))
        a->tension = (raw - ARM_LOADCELL_OFFSET) * ARM_LOADCELL_SCALE;
    float r;
    if (hal_tof_poll(&r) == 0) a->tof = r;

    if (a->tick % ARM_FRAME_DIV == 0) send_frame(a);
}

void arm_force_estop(arm_t *a)
{
    a->estop = 1;
    a->armed = a->tracking = 0;
    hal_servo_power(0);
    for (int i = 0; i < ARM_N_WINCH; ++i) hal_servo_pulse_us(i, 1500.0f);
}
