/*
 * arm_config.h -- the numbers that describe THIS arm and board.
 */
#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

#define ARM_TICK_HZ          500     /* arm_tick() rate: winch loops + encoders   */
/* One IMU node is read per tick, round robin: 167 Hz per node, 3-4 samples
 * per frame. I2C time per tick at 400 kHz, blocking: six encoders ~1.2 ms +
 * one node ~0.5 ms = ~1.7 ms of the 2 ms tick. */
#define ARM_FRAME_DIV        10      /* SENSORS frame every 10 ticks (50 Hz)      */
#define ARM_CMD_TIMEOUT_MS   100     /* no valid COMMAND for this long -> HOLD    */


#define ARM_MUX_ADDR         0x70
#define ARM_ENC_MUX_CH(i)    (i)
#define ARM_IMU_MUX_CH(i)    (i)
#define ARM_USE_MAG          1       /* 0 if the nodes have no HMC5883L           */
#define ARM_I2C_FAILS_RECOVER 3      /* consecutive failures before bus recovery  */


#define ARM_ENC_SIGN         { 1, -1, 1, -1, 1, -1 }   /* set so +angle winds in */
#define ARM_SERVO_REVERSED   { 0, 1, 0, 1, 0, 1 }
#define ARM_THETA_LIMIT_RAD  12.0f   /* soft limit; Pi sends tighter ones         */


#define ARM_KP 12.0f
#define ARM_KI 40.0f
#define ARM_KD 0.02f
#define ARM_I_LIMIT 0.6f
#define ARM_W_FULL 6.0f
#define ARM_DEADBAND 0.06f
#define ARM_HOLD_TOL 0.003f          /* rad, ~2 encoder counts                    */
#define ARM_STALL_SPEED 0.8f
#define ARM_STALL_MOTION 0.05f
#define ARM_STALL_MS 300.0f
#define ARM_DEFAULT_RATE 2.0f        /* rad/s if the Pi sends 0                   */

/* ---- sensors ------------------------------------------------------------ */
#define ARM_GYRO_LSB_PER_DPS  65.5f  /* MPU6050 +-500 dps                         */
#define ARM_ACCEL_LSB_PER_G   4096.0f/* MPU6050 +-8 g: 2 g pull-ups + vibration   */
#define ARM_MAG_LSB_PER_GAUSS 1090.0f/* HMC5883L +-1.3 Ga                         */
#define ARM_LOADCELL_OFFSET   0
#define ARM_LOADCELL_SCALE    0.0f   /* 0 = no load cell: sends NaN               */

#endif
