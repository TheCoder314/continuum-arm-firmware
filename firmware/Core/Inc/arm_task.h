#ifndef ARM_TASK_H
#define ARM_TASK_H

#include <stdint.h>
#include "arm_protocol.h"
#include "servo_loop.h"

typedef struct {
    servo_loop_t loop[ARM_N_WINCH];
    enc_unwrap_t enc[ARM_N_WINCH];
    float    theta[ARM_N_WINCH];
    int      enc_fail[ARM_N_WINCH];      /* consecutive failed reads         */
    int      enc_lost[ARM_N_WINCH];      /* latched: unwrap no longer valid  */
    int      imu_up[ARM_N_IMU], mag_up[ARM_N_IMU];
    float    gsum[ARM_N_IMU][3], asum[ARM_N_IMU][3], mag[ARM_N_IMU][3];
    int      nimu[ARM_N_IMU];
    float    bg[3], ba[3];
    int      nbase;
    float    tension, tof;
    int      bus_fail[2];
    uint32_t tick, last_cmd_us;
    int      have_cmd, armed, tracking, estop, watchdog;
    uint16_t sticky;
    uint16_t tx_seq;
    uint32_t frames_sent, frames_dropped, cmds_ok;
    arm_command_t cmd;
    arm_parser_t  parser;
} arm_t;

void arm_init(arm_t *a);
void arm_tick(arm_t *a);

/* E-stop from the flight side (an RC switch, a failsafe, a crash detector):
void arm_force_estop(arm_t *a);

#endif
