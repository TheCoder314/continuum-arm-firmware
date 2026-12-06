
#include "arm_task.h"
#include "arm_hal.h"
#include "arm_config.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL: " __VA_ARGS__); printf("\n"); fails++; } \
                           else { printf("ok:   " __VA_ARGS__); printf("\n"); } } while (0)

static uint32_t now_us;
static double spool[6], load[6];          /* true spool angle (rad), load torque / stall */
static float pulse[6] = {1500, 1500, 1500, 1500, 1500, 1500};
static int powered, enc_dead[6], imu_bus_hung, recover_calls[2];
static int gyro_phase;
static uint8_t rx[4096]; static int rx_n, rx_i;
static uint8_t tx_log[1 << 20]; static int tx_n;
static const int ENC_SIGN_T[6] = ARM_ENC_SIGN, REV_T[6] = ARM_SERVO_REVERSED;

uint32_t hal_micros(void) { return now_us; }
static int raw_of(double th) { double r = fmod(th, 2 * M_PI); if (r < 0) r += 2 * M_PI; return (int)(r / (2 * M_PI) * 4096) & 4095; }
static void be(uint8_t *p, int16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }

int hal_i2c_read(int bus, int ch, uint8_t addr, uint8_t reg, uint8_t *b, uint16_t n)
{
    if (bus == ARM_BUS_ENC && addr == 0x36) {
        if (enc_dead[ch]) return -1;
        if (reg == 0x0B) { b[0] = 0x20; return 0; }
        int r = raw_of(ENC_SIGN_T[ch] * spool[ch]);
        b[0] = (uint8_t)(r >> 8); b[1] = (uint8_t)r; return 0;
    }
    if (bus == ARM_BUS_IMU) {
        if (imu_bus_hung) return -1;
        if (addr == 0x68 && reg == 0x75) { b[0] = 0x68; return 0; }
        if (addr == 0x68 && reg == 0x3B && n == 14) {
            memset(b, 0, 14);
            be(b + 4, 4096);                               /* +1 g on z */
            /* gyro x alternates 0.2 / 0.6 rad/s sample to sample: a frame that
             * averages its 3-4 samples reports 0.33-0.47, one that forwards a
             * single sample reports 0.2 or 0.6 */
            double w = (gyro_phase++ % 2) ? 0.6 : 0.2;
            be(b + 8, (int16_t)lround(w / (M_PI / 180) * 65.5));
            return 0;
        }
        if (addr == 0x1E && reg == 0x0A) { b[0] = 'H'; b[1] = '4'; b[2] = '3'; return 0; }
        if (addr == 0x1E) { memset(b, 0, n); return 0; }
    }
    return -1;
}
int hal_i2c_write(int bus, int ch, uint8_t a, uint8_t r, const uint8_t *b, uint16_t n)
{ (void)ch; (void)a; (void)r; (void)b; (void)n; return (bus == ARM_BUS_IMU && imu_bus_hung) ? -1 : 0; }
void hal_i2c_recover(int bus) { recover_calls[bus]++; }
void hal_servo_pulse_us(int ch, float us) { pulse[ch] = us; }
void hal_servo_power(int on) { powered = on; }
int hal_uart_tx(const uint8_t *b, uint16_t n) { if (tx_n + n < (int)sizeof tx_log) { memcpy(tx_log + tx_n, b, n); tx_n += n; } return 0; }
int hal_uart_rx(uint8_t *b) { if (rx_i >= rx_n) return 0; *b = rx[rx_i++]; return 1; }
int hal_base_imu(float g[3], float f[3]) { g[0] = g[1] = g[2] = 0; f[0] = f[1] = 0; f[2] = 9.81f; return 0; }
int hal_hx711_poll(int32_t *raw) { (void)raw; return 0; }
int hal_tof_poll(float *m) { (void)m; return -1; }

static void physics(double dt)
{
    for (int i = 0; i < 6; ++i) {
        double d = powered ? (pulse[i] - 1500.0) / 500.0 : 0.0;
        if (REV_T[i]) d = -d;
        if (fabs(d) < 0.06) d = 0; else d = (d > 0 ? 1 : -1) * (fabs(d) - 0.06) / 0.94;
        double w = 6.0 * (d - load[i]);
        if (d == 0 && fabs(load[i]) < 0.2) w = 0;
        spool[i] += w * dt;
    }
}

static void send_cmd(uint16_t flags, const float tgt[6], float rate)
{
    arm_command_t c = {0};
    c.flags = flags; c.max_rate = rate;
    for (int i = 0; i < 6; ++i) c.target_rad[i] = tgt ? tgt[i] : 0;
    static uint16_t seq;
    rx_n = rx_i = 0;
    rx_n = (int)arm_encode_command(&c, seq++, rx, sizeof rx);
}

static arm_t A;
static arm_sensors_t last; static int frames;
static void run(double T, int cmd_every_ms, uint16_t flags, const float *tgt)
{
    int ticks = (int)(T * ARM_TICK_HZ);
    for (int k = 0; k < ticks; ++k) {
        if (cmd_every_ms && (now_us / 1000) % cmd_every_ms == 0 && now_us % 1000 < 2000 / 1)
            if ((now_us % (cmd_every_ms * 1000)) < 2000) send_cmd(flags, tgt, 2.0f);
        arm_tick(&A);
        physics(1.0 / ARM_TICK_HZ);
        now_us += 1000000 / ARM_TICK_HZ;
    }
    arm_parser_t p; arm_parser_init(&p);
    for (int i = 0; i < tx_n; ++i)
        if (arm_parser_feed(&p, tx_log[i]) == ARM_MSG_SENSORS) {
            uint8_t len; uint16_t seq;
            const uint8_t *pl = arm_parser_payload(&p, &len, &seq);
            if (arm_decode_sensors(pl, len, &last) == 0) frames++;
        }
    tx_n = 0;
}

int main(void)
{
    arm_init(&A);
    frames = 0; run(1.0, 0, 0, NULL);
    CHECK(frames == 50 && !powered && pulse[0] == 1500 && last.status == 0,
          "no commands: unpowered, neutral, 50 frames/s (%d), status 0x%x", frames, last.status);
    CHECK(fabs(last.gyro[0][0] - 0.4) < 0.075 && fabs(last.accel[1][2] - 9.81) < 0.02,
          "gyro is the frame mean (%.3f rad/s from samples of 0.2/0.6); accel +1 g (%.2f)", last.gyro[0][0], last.accel[1][2]);

    float tgt[6] = {3.0f, -2.0f, 1.0f, 0.5f, -0.5f, 2.5f};
    run(3.0, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    double worst = 0;
    for (int i = 0; i < 6; ++i) worst = fmax(worst, fabs(last.winch_rad[i] - tgt[i]));
    CHECK(powered && (last.status & ARM_ST_TRACKING) && worst < 0.006,
          "ARM|TRACK: all six winches reach targets (worst %.4f rad), status 0x%x", worst, last.status);
    int dir_ok = 1;
    for (int i = 0; i < 6; ++i) dir_ok &= fabs(spool[i] - tgt[i]) < 0.01;  
    CHECK(dir_ok, "encoder signs and servo reversal consistent on every channel");

    /* 3. Pi goes silent while a tendon is loaded: watchdog HOLD, stays powered */
    load[0] = 0.5;
    double before = last.winch_rad[0];
    run(1.0, 0, 0, NULL);
    CHECK(powered && (last.status & ARM_ST_WATCHDOG) && !(last.status & ARM_ST_TRACKING)
          && fabs(last.winch_rad[0] - before) < 0.01,
          "Pi silent 1 s with 50%% load: WATCHDOG, powered, winch held (moved %.4f rad)",
          last.winch_rad[0] - before);

    run(0.1, 20, ARM_CMD_ESTOP, NULL);
    int es = !powered && (last.status & ARM_ST_ESTOP);
    run(0.5, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    CHECK(es && !powered && (last.status & ARM_ST_ESTOP),
          "ESTOP cuts power and stays latched through ARM|TRACK commands");
    run(0.1, 20, ARM_CMD_CLEAR_FAULT, NULL);
    run(0.5, 20, ARM_CMD_ARM, NULL);
    CHECK(powered && !(last.status & ARM_ST_ESTOP) && !(last.status & ARM_ST_TRACKING),
          "CLEAR_FAULT without ARM releases it; re-ARM holds (status 0x%x)", last.status);
    load[0] = 0;

    enc_dead[2] = 1;
    run(0.5, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    CHECK((last.faults & ARM_F_ENCODER) && pulse[2] == 1500.0f && powered,
          "encoder 2 unreadable: F_ENCODER, winch 2 neutral (%.0f us)", pulse[2]);
    enc_dead[2] = 0;

    imu_bus_hung = 1;
    run(0.2, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    CHECK(recover_calls[ARM_BUS_IMU] > 0 && (last.faults & ARM_F_I2C_BUS)
          && (last.faults & (ARM_F_IMU0 | ARM_F_IMU1 | ARM_F_IMU2)) == 7,
          "IMU bus hung: %d recoveries, F_I2C_BUS + all IMU faults (0x%x)", recover_calls[1], last.faults);
    imu_bus_hung = 0;
    run(2.5, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    CHECK(!(last.faults & 7), "IMU bus back: nodes re-initialised, IMU faults clear (0x%x)", last.faults);

    load[1] = -1.3;
    run(1.0, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    CHECK((last.faults & ARM_F_STALL) && !(last.status & ARM_ST_TRACKING),
          "130%% load on winch 1: F_STALL latched, tracking stopped");

    run(0.1, 20, ARM_CMD_CLEAR_FAULT, NULL);
    run(0.3, 20, ARM_CMD_ARM, NULL);
    int was = powered;
    arm_force_estop(&A);
    run(0.3, 20, ARM_CMD_ARM | ARM_CMD_TRACK, tgt);
    CHECK(was && !powered && (last.status & ARM_ST_ESTOP), "RC e-stop latches against Pi ARM commands");

    uint32_t c0 = A.cmds_ok;
    for (int i = 0; i < 300; ++i) rx[i] = (uint8_t)(i * 37 + 0xA5);
    rx_n = 300; rx_i = 0;
    arm_tick(&A);
    CHECK(A.cmds_ok == c0, "300 bytes of line noise: no command accepted");

    printf(fails ? "\n%d FAILED\n" : "\nall arm-task tests passed\n", fails);
    return fails != 0;
}
