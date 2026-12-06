#ifndef ARM_HAL_H
#define ARM_HAL_H

#include <stdint.h>

#define ARM_BUS_ENC 0     /* I2C bus with the winch encoders (at the winches)   */
#define ARM_BUS_IMU 1     /* I2C bus running up the arm to the IMU nodes        */

uint32_t hal_micros(void);


int  hal_i2c_read (int bus, int mux_ch, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t n);
int  hal_i2c_write(int bus, int mux_ch, uint8_t addr, uint8_t reg, const uint8_t *buf, uint16_t n);
/* Hung bus (slave holding SDA low): clock SCL 9 times, STOP, re-init peripheral. */
void hal_i2c_recover(int bus);

/* Winch servo pulse width in microseconds (TIM output compare). */
void hal_servo_pulse_us(int ch, float us);
/* Servo supply rail (MOSFET on the servo BEC). 0 = unpowered: the gearboxes
 * back-drive and the arm goes slack. */
void hal_servo_power(int on);

/* UART to the Raspberry Pi. tx: start a DMA transfer, return 0 if started,
 * nonzero if the previous transfer is still running (frame is dropped).
 * rx: pop one byte from the DMA ring buffer, return 1 if a byte was read. */
int  hal_uart_tx(const uint8_t *buf, uint16_t n);
int  hal_uart_rx(uint8_t *byte);

/* Flight-controller IMU, body frame, rad/s and m/s^2: whatever the flight
 * code last read. Return 0 if valid. */
int  hal_base_imu(float gyro[3], float accel[3]);

/* HX711 load cell: return 1 and the raw 24-bit count when a new sample is
 * ready (DOUT low), 0 otherwise.  */
int  hal_hx711_poll(int32_t *raw);

/* Time-of-flight range in metres; return 0 if a new valid range was read. */
int  hal_tof_poll(float *m);

#endif
