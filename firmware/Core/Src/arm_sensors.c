#include "arm_sensors.h"
#include "arm_hal.h"
#include "arm_config.h"

#define DEG2RAD 0.017453292519943295f
#define G0 9.80665f

static int16_t be16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }
static int wr(int bus, int ch, uint8_t a, uint8_t reg, uint8_t v) { return hal_i2c_write(bus, ch, a, reg, &v, 1); }

int mpu6050_init(int bus, int ch)
{
    uint8_t who = 0;
    if (hal_i2c_read(bus, ch, MPU6050_ADDR, 0x75, &who, 1) || who != 0x68) return -1; /* WHO_AM_I */
    if (wr(bus, ch, MPU6050_ADDR, 0x6B, 0x01)) return -1;   /* PWR_MGMT_1: awake, PLL on gyro X  */
    if (wr(bus, ch, MPU6050_ADDR, 0x1A, 0x03)) return -1;   /* CONFIG: DLPF 44 Hz (anti-alias for */
                                                            /* the 250 Hz read; frame avg after) */
    if (wr(bus, ch, MPU6050_ADDR, 0x19, 0x03)) return -1;   /* SMPLRT_DIV: 1 kHz / 4 = 250 Hz    */
    if (wr(bus, ch, MPU6050_ADDR, 0x1B, 0x08)) return -1;   /* GYRO_CONFIG  +-500 dps            */
    if (wr(bus, ch, MPU6050_ADDR, 0x1C, 0x10)) return -1;   /* ACCEL_CONFIG +-8 g                */
    return 0;
}

int mpu6050_read(int bus, int ch, float gyro[3], float accel[3])
{
    uint8_t b[14];                                          /* ACCEL_XOUT_H .. GYRO_ZOUT_L       */
    if (hal_i2c_read(bus, ch, MPU6050_ADDR, 0x3B, b, 14)) return -1;
    for (int i = 0; i < 3; ++i) {
        accel[i] = be16(b + 2 * i) / ARM_ACCEL_LSB_PER_G * G0;
        gyro[i]  = be16(b + 8 + 2 * i) / ARM_GYRO_LSB_PER_DPS * DEG2RAD;
    }
    return 0;
}

int hmc5883l_init(int bus, int ch)
{
    uint8_t id[3];
    if (hal_i2c_read(bus, ch, HMC5883L_ADDR, 0x0A, id, 3) || id[0] != 'H') return -1; /* ID "H43" */
    if (wr(bus, ch, HMC5883L_ADDR, 0x00, 0x18)) return -1;  /* CRA: 75 Hz, 1 sample             */
    if (wr(bus, ch, HMC5883L_ADDR, 0x01, 0x20)) return -1;  /* CRB: +-1.3 Ga                    */
    if (wr(bus, ch, HMC5883L_ADDR, 0x02, 0x00)) return -1;  /* MODE: continuous                 */
    return 0;
}

int hmc5883l_read(int bus, int ch, float m[3])
{
    uint8_t b[6];                                           /* order on the wire: X, Z, Y        */
    if (hal_i2c_read(bus, ch, HMC5883L_ADDR, 0x03, b, 6)) return -1;
    const float k = 100.0f / ARM_MAG_LSB_PER_GAUSS;         /* 1 Ga = 100 uT                     */
    m[0] = be16(b) * k; m[2] = be16(b + 2) * k; m[1] = be16(b + 4) * k;
    return 0;
}

int as5600_check(int bus, int ch)
{
    uint8_t st;
    if (hal_i2c_read(bus, ch, AS5600_ADDR, 0x0B, &st, 1)) return -1;  /* STATUS            */
    if (!(st & 0x20)) return -2;                            /* MD: no magnet                     */
    if (st & 0x18) return -3;                               /* ML/MH: magnet too weak/strong     */
    return 0;
}

int as5600_read(int bus, int ch, int *raw)
{
    uint8_t b[2];
    if (hal_i2c_read(bus, ch, AS5600_ADDR, 0x0C, b, 2)) return -1;   /* RAW ANGLE (no filter) */
    *raw = ((b[0] & 0x0F) << 8) | b[1];
    return 0;
}
