#include "arm_task.h"

static arm_t arm;
void arm_hal_uart_start(void);

#ifdef USE_FREERTOS
#include "cmsis_os.h"

void ArmTask(void *arg)
{
    (void)arg;
    arm_init(&arm);
    arm_hal_uart_start();
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        arm_tick(&arm);
        vTaskDelayUntil(&last, pdMS_TO_TICKS(2));                /* 500 Hz */
    }
}

#else

void arm_background_init(void) { arm_init(&arm); arm_hal_uart_start(); }
void arm_background_poll(uint32_t now_us)
{
    static uint32_t next;
    if ((int32_t)(now_us - next) >= 0) { next += 2000; arm_tick(&arm); }
}
#endif
