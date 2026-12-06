#include "arm_hal.h"
#include "main.h"           
#include <math.h>

#ifndef ARM_SERVO_PWM_HZ
#define ARM_SERVO_PWM_HZ 50  
#endif
#define I2C_TIMEOUT_MS 2

extern I2C_HandleTypeDef  hi2c1, hi2c2;
extern TIM_HandleTypeDef  htim2, htim3, htim4;
extern UART_HandleTypeDef huart_pi;          
extern DMA_HandleTypeDef  hdma_pi_rx;

static I2C_HandleTypeDef *const BUS[2] = { &hi2c1, &hi2c2 };
static int mux_cur[2] = { -2, -2 };         

uint32_t hal_micros(void) { return __HAL_TIM_GET_COUNTER(&htim2); }

static int mux_select(int bus, int ch)
{
    if (ch < 0 || ch == mux_cur[bus]) return 0;
    uint8_t m = (uint8_t)(1u << ch);
    if (HAL_I2C_Master_Transmit(BUS[bus], 0x70 << 1, &m, 1, I2C_TIMEOUT_MS) != HAL_OK) {
        mux_cur[bus] = -2;
        return -1;
    }
    mux_cur[bus] = ch;
    return 0;
}

int hal_i2c_read(int bus, int ch, uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t n)
{
    if (mux_select(bus, ch)) return -1;
    return HAL_I2C_Mem_Read(BUS[bus], addr << 1, reg, I2C_MEMADD_SIZE_8BIT, buf, n,
                            I2C_TIMEOUT_MS) != HAL_OK;
}

int hal_i2c_write(int bus, int ch, uint8_t addr, uint8_t reg, const uint8_t *buf, uint16_t n)
{
    if (mux_select(bus, ch)) return -1;
    return HAL_I2C_Mem_Write(BUS[bus], addr << 1, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)buf,
                             n, I2C_TIMEOUT_MS) != HAL_OK;
}

/* Bus recovery (NXP UM10204 3.1.16): a slave stuck mid-byte holds SDA low;
 * clock SCL up to 9 times until it lets go, then generate a STOP. */
void hal_i2c_recover(int bus)
{
    I2C_HandleTypeDef *h = BUS[bus];
    GPIO_TypeDef *port = bus ? I2C2_SCL_GPIO_Port : I2C1_SCL_GPIO_Port;
    uint16_t scl = bus ? I2C2_SCL_Pin : I2C1_SCL_Pin;
    uint16_t sda = bus ? I2C2_SDA_Pin : I2C1_SDA_Pin;   
    HAL_I2C_DeInit(h);
    GPIO_InitTypeDef g = {0};
    g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin = scl | sda;
    HAL_GPIO_Init(port, &g);
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);
    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(port, sda) == GPIO_PIN_RESET; ++i) {
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_RESET); for (volatile int d = 0; d < 200; ++d) {}
        HAL_GPIO_WritePin(port, scl, GPIO_PIN_SET);   for (volatile int d = 0; d < 200; ++d) {}
    }
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_RESET); for (volatile int d = 0; d < 200; ++d) {}
    HAL_GPIO_WritePin(port, sda, GPIO_PIN_SET);                         /* STOP */
    HAL_I2C_Init(h);                                                    /* back to AF */
    mux_cur[bus] = -2;
}

void hal_servo_pulse_us(int ch, float us)
{
    if (us < 1000.0f) us = 1000.0f;
    if (us > 2000.0f) us = 2000.0f;
    static TIM_HandleTypeDef *const T[6] = { &htim3, &htim3, &htim3, &htim3, &htim4, &htim4 };
    static const uint32_t C[6] = { TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4,
                                   TIM_CHANNEL_1, TIM_CHANNEL_2 };
    __HAL_TIM_SET_COMPARE(T[ch], C[ch], (uint32_t)lrintf(us));
}

void hal_servo_power(int on)
{
    HAL_GPIO_WritePin(SERVO_EN_GPIO_Port, SERVO_EN_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ---- UART: TX by DMA, RX by circular DMA read as a ring ---------------- */
#define RX_RING 512
static uint8_t rx_ring[RX_RING];
static uint16_t rx_tail;

void arm_hal_uart_start(void)    /* call once from main() after MX_*_Init */
{
    HAL_UART_Receive_DMA(&huart_pi, rx_ring, RX_RING);
}

int hal_uart_tx(const uint8_t *buf, uint16_t n)
{
    if (huart_pi.gState != HAL_UART_STATE_READY) return -1;         /* still sending */
    return HAL_UART_Transmit_DMA(&huart_pi, (uint8_t *)buf, n) != HAL_OK;
}

int hal_uart_rx(uint8_t *byte)
{
    uint16_t head = RX_RING - __HAL_DMA_GET_COUNTER(&hdma_pi_rx);
    if (head == rx_tail) return 0;
    *byte = rx_ring[rx_tail];
    rx_tail = (uint16_t)((rx_tail + 1) % RX_RING);
    return 1;
}


extern int fc_imu_latest(float gyro[3], float accel[3]);
int hal_base_imu(float g[3], float f[3]) { return fc_imu_latest(g, f); }

/* ---- HX711: bit-banged, only when a conversion is ready (DOUT low) ----- *
 * 25 pulses = channel A, gain 128. ~30 us with interrupts ON; a pulse held
 * high > 60 us powers the chip down, so keep SCK pulses short and do not
 * call this from a context that can be preempted for that long, or accept
 * the occasional reset (the next read is just late). */
int hal_hx711_poll(int32_t *raw)
{
    if (HAL_GPIO_ReadPin(HX711_DOUT_GPIO_Port, HX711_DOUT_Pin) != GPIO_PIN_RESET) return 0;
    uint32_t v = 0;
    for (int i = 0; i < 25; ++i) {
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_SET);
        for (volatile int d = 0; d < 10; ++d) {}
        if (i < 24) v = (v << 1) | (HAL_GPIO_ReadPin(HX711_DOUT_GPIO_Port, HX711_DOUT_Pin) == GPIO_PIN_SET);
        HAL_GPIO_WritePin(HX711_SCK_GPIO_Port, HX711_SCK_Pin, GPIO_PIN_RESET);
        for (volatile int d = 0; d < 10; ++d) {}
    }
    *raw = (int32_t)(v << 8) >> 8;                                      /* sign-extend */
    return 1;
}

int hal_tof_poll(float *m) { (void)m; return -1; }
