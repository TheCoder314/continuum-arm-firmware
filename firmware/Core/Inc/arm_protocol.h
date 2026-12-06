/*
 * arm_protocol.h -- UART link between the STM32 board and the Raspberry Pi 5.
 */
#ifndef ARM_PROTOCOL_H
#define ARM_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ARM_SYNC0 0xA5u
#define ARM_SYNC1 0x5Au

#define ARM_MSG_SENSORS 0x01u
#define ARM_MSG_COMMAND 0x02u

#define ARM_N_WINCH 6
#define ARM_N_IMU   3

#define ARM_FRAME_OVERHEAD 8
#define ARM_MAX_PAYLOAD    255

#define ARM_ST_ARMED        (1u << 0)   /* servos powered and loops running   */
#define ARM_ST_TRACKING     (1u << 1)   /* following Pi targets (else holding) */
#define ARM_ST_WATCHDOG     (1u << 2)   /* no valid COMMAND recently -> hold   */
#define ARM_ST_ESTOP        (1u << 3)   /* emergency stop latched              */

#define ARM_F_IMU0          (1u << 0)
#define ARM_F_IMU1          (1u << 1)
#define ARM_F_IMU2          (1u << 2)
#define ARM_F_ENCODER       (1u << 3)   /* any winch encoder unreadable        */
#define ARM_F_STALL         (1u << 4)   /* winch commanded but not moving      */
#define ARM_F_LIMIT         (1u << 5)   /* target clipped to soft angle limit  */
#define ARM_F_I2C_BUS       (1u << 6)   /* bus hung and was recovered          */
#define ARM_F_LOADCELL      (1u << 7)
#define ARM_F_BASE_IMU      (1u << 8)

#define ARM_CMD_ARM         (1u << 0)   /* request servos powered              */
#define ARM_CMD_TRACK       (1u << 1)   /* follow targets; clear = hold        */
#define ARM_CMD_ESTOP       (1u << 2)   /* cut servo power, latch              */
#define ARM_CMD_CLEAR_FAULT (1u << 3)

typedef struct {
    uint32_t t_us;                        /* STM32 timestamp, microseconds     */
    uint16_t status;
    uint16_t faults;
    float    winch_rad[ARM_N_WINCH];      /* encoder angle, unwrapped          */
    float    gyro[ARM_N_IMU][3];          /* arm IMUs, own frame, rad/s        */
    float    accel[ARM_N_IMU][3];         /* specific force, own frame, m/s^2  */
    float    mag[ARM_N_IMU][3];           /* uT (may be unused)                */
    float    base_gyro[3];                /* flight-controller IMU             */
    float    base_accel[3];
    float    tof_m;                       /* tip range, NaN if no return       */
    float    tension_n;                   /* load cell on one channel, NaN off */
} arm_sensors_t;                          /* 8 + 24 + 108 + 24 + 8 = 172 bytes */

typedef struct {
    uint16_t flags;
    uint16_t reserved;
    float    target_rad[ARM_N_WINCH];     /* winch angle targets               */
    float    max_rate;                    /* rad/s slew limit                  */
} arm_command_t;                          /* 4 + 24 + 4 = 32 bytes             */

#define ARM_SENSORS_LEN 172
#define ARM_COMMAND_LEN 32

uint16_t arm_crc16(const uint8_t *data, size_t n);

size_t arm_encode_sensors(const arm_sensors_t *m, uint16_t seq,
                          uint8_t *out, size_t cap);
size_t arm_encode_command(const arm_command_t *m, uint16_t seq,
                          uint8_t *out, size_t cap);

typedef struct {
    uint8_t  buf[ARM_MAX_PAYLOAD + ARM_FRAME_OVERHEAD];
    size_t   n;
    uint32_t crc_errors;
    uint32_t frames_ok;
} arm_parser_t;

void arm_parser_init(arm_parser_t *p);

uint8_t arm_parser_feed(arm_parser_t *p, uint8_t byte);
const uint8_t *arm_parser_payload(const arm_parser_t *p, uint8_t *len,
                                  uint16_t *seq);

int arm_decode_sensors(const uint8_t *payload, uint8_t len, arm_sensors_t *m);
int arm_decode_command(const uint8_t *payload, uint8_t len, arm_command_t *m);

#ifdef __cplusplus
}
#endif
#endif /* ARM_PROTOCOL_H */
