/**
 * @file system.h
 * @brief ws-hal-stm32f7 SYSTEM — nestable interrupt masking and software reset.
 */
#ifndef WS_WS_HAL_STM32F7_SYSTEM_H
#define WS_WS_HAL_STM32F7_SYSTEM_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Mask all configurable interrupts and return the previous mask state.
 *
 * Nestable and usable from thread or ISR context. HardFault and NMI stay
 * enabled. Keep the masked section short, and always hand the returned value
 * back to ws_irq_restore(). The signature matches the `lock` hook of ws-bus.
 */
uint32_t ws_irq_save(void);

/** @brief Restore the mask state returned by the matching ws_irq_save(). */
void ws_irq_restore(uint32_t state);

/** @brief Request a system reset. Does not return on target; the host fake only counts it. */
void ws_system_reset(void);

#if defined(WS_HAL_STM32F7_HOST_FAKE)
void ws_system_fake_reset(void);
/** @brief True while at least one ws_irq_save() is outstanding. */
bool ws_system_fake_irq_masked(void);
uint32_t ws_system_fake_irq_save_count(void);
uint32_t ws_system_fake_reset_count(void);
#endif /* WS_HAL_STM32F7_HOST_FAKE */

#ifdef __cplusplus
}
#endif

#endif /* WS_WS_HAL_STM32F7_SYSTEM_H */
