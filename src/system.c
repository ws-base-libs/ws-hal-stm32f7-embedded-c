/**
 * @file system.c
 * @brief ws-hal-stm32f7 SYSTEM — TARGET implementation (Cortex-M7 PRIMASK, AIRCR reset).
 */
#if !defined(STM32F746xx) && !defined(STM32F767xx)
#error "ws-hal-stm32f7 target build requires STM32F746xx or STM32F767xx"
#endif

#include "stm32f7xx.h"

#include <ws/hal/stm32f7/system.h>

uint32_t ws_irq_save(void)
{
    const uint32_t state = __get_PRIMASK();
    __disable_irq();
    return state;
}

void ws_irq_restore(uint32_t state)
{
    __set_PRIMASK(state);
}

void ws_system_reset(void)
{
    NVIC_SystemReset();
}
