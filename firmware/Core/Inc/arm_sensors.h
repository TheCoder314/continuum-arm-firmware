/* arm_sensors.h -- MPU6050, HMC5883L and AS5600 over arm_hal I2C. */
#ifndef ARM_SENSORS_H
#define ARM_SENSORS_H
#include <stdint.h>

#define MPU6050_ADDR  0x68
#define HMC5883L_ADDR 0x1E
#define AS5600_ADDR   0x36

int mpu6050_init(int bus, int ch);                 /* 0 ok                        */
int mpu6050_read(int bus, int ch, float gyro[3], float accel[3]);  /* rad/s, m/s^2 */
int hmc5883l_init(int bus, int ch);
int hmc5883l_read(int bus, int ch, float mag_uT[3]);
int as5600_check(int bus, int ch);                 /* 0 = magnet present, in range */
int as5600_read(int bus, int ch, int *raw12);      /* RAW ANGLE, 0..4095           */

#endif
