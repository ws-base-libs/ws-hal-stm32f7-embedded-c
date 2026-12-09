/**
 * @file timer.h
 * @brief ws-hal-stm32f7 TIMER — periodic basic timers on TIM6 / TIM7 (APB1).
 *
 * Uses STM32F7 basic 16-bit timers TIM6 (`TIM6_DAC_IRQHandler`) and TIM7
 * (`TIM7_IRQHandler`) on APB1 so TIM2 (64-bit monotonic timebase) and SysTick
 * (FreeRTOS) remain untouched with zero pin or IRQ conflicts.
 *
 * Includes <ws/hal/stm32f7/rcc.h> and enables TIM6/TIM7 clocks strictly through
 * rcc.h (never touches RCC registers directly).
 */
#ifndef WS_WS_HAL_STM32F7_TIMER_H
#define WS_WS_HAL_STM32F7_TIMER_H

#include <stdbool.h>
#include <stdint.h>

#include <ws/error/error.h>
#include <ws/hal/stm32f7/rcc.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WS_TIMER_OK = 0,
    WS_TIMER_BAD_CONFIG, /**< NULL handle/cfg, invalid instance, or underivable period. */
    WS_TIMER_NOT_INIT, /**< Start/stop called on uninitialized handle. */
} ws_timer_err_t;
WS_ERROR_TYPE(ws_timer_err_t, ws_timer_error_t);

typedef enum {
    WS_TIMER_6 = 0, /**< TIM6 (APB1 basic 16-bit timer, TIM6_DAC_IRQn). */
    WS_TIMER_7, /**< TIM7 (APB1 basic 16-bit timer, TIM7_IRQn). */
} ws_timer_instance_t;

#define WS_TIMER_INSTANCE_COUNT (WS_TIMER_7 + 1)

/** @brief Periodic timer callback (invoked in ISR context on target hardware). */
typedef void (*ws_timer_cb_t)(void *ctx);

/**
 * @brief Periodic timer configuration.
 *
 * - instance:   WS_TIMER_6 or WS_TIMER_7.
 * - period_us:  periodic update interval in microseconds (> 0, derivable in 16-bit PSC/ARR).
 * - tim_clk_hz: 0 to auto-query ws_rcc_apb1_tim_hz() (recommended), or explicit Hz.
 * - callback:   optional callback invoked on each update event (may be NULL).
 */
typedef struct {
    ws_timer_instance_t instance;
    uint32_t period_us;
    uint32_t tim_clk_hz;
    ws_timer_cb_t callback;
    void *cb_ctx;
} ws_timer_cfg_t;

typedef struct {
    ws_timer_instance_t instance;
    uint32_t period_us;
    uint32_t psc;
    uint32_t arr;
    bool initialized;
    bool running;
} ws_timer_t;

/** @brief Configure timer prescaler/auto-reload and callback; leaves timer STOPPED. */
ws_timer_error_t ws_timer_init(ws_timer_t *tim, const ws_timer_cfg_t *cfg);

/** @brief Reset counter to 0 and start periodic update interrupts. */
ws_timer_error_t ws_timer_start(ws_timer_t *tim);

/** @brief Stop timer and disable its update interrupt immediately. */
ws_timer_error_t ws_timer_stop(ws_timer_t *tim);

/** @brief Return true if @p tim is initialized and currently running. */
bool ws_timer_is_running(const ws_timer_t *tim);

#if defined(WS_HAL_STM32F7_HOST_FAKE)
typedef struct {
    bool configured;
    bool running;
    uint32_t period_us;
    uint32_t psc;
    uint32_t arr;
    uint64_t tick_count;
} ws_timer_fake_state_t;

void ws_timer_fake_reset(void);
/** @brief Fire @p count periodic ticks on @p instance (no-op if stopped or unconfigured). */
void ws_timer_fake_tick(ws_timer_instance_t instance, uint32_t count);
/** @brief Advance all running timers by @p delta_us, invoking callbacks for each period elapsed. */
void ws_timer_fake_advance_us(uint64_t delta_us);
bool ws_timer_fake_get_state(ws_timer_instance_t instance, ws_timer_fake_state_t *out);
#endif /* WS_HAL_STM32F7_HOST_FAKE */

#ifdef __cplusplus
}
#endif

#endif /* WS_WS_HAL_STM32F7_TIMER_H */
