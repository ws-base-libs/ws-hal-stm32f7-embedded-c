/**
 * @file iwdg.h
 * @brief ws-hal-stm32f7 IWDG — independent watchdog on the LSI clock.
 *
 * Once started the IWDG cannot be stopped except by a reset (RM0410 §30).
 * Feed it only from a check that proves the whole system is alive, never from a
 * timer interrupt, which keeps running when the application has hung.
 *
 * Accuracy: the LSI is specified at 17..47 kHz with 32 kHz typical (DS11532), so
 * the real timeout lies between about 0.68x and 1.89x the configured value.
 *
 * Debug halt: by default the IWDG keeps counting while a debugger halts the core,
 * but OpenOCD's stm32f7x.cfg sets DBGMCU_APB1_FZ.DBG_IWDG_STOP and freezes it.
 */
#ifndef WS_WS_HAL_STM32F7_IWDG_H
#define WS_WS_HAL_STM32F7_IWDG_H

#include <stdbool.h>
#include <stdint.h>

#include <ws/error/error.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Longest nominal timeout: 4096 counts at LSI/256 with LSI = 32 kHz. */
#define WS_IWDG_MAX_TIMEOUT_MS (32768u)

typedef enum {
    WS_IWDG_OK = 0,
    WS_IWDG_BAD_CONFIG, /**< NULL cfg, or timeout_ms outside 1..WS_IWDG_MAX_TIMEOUT_MS. */
    WS_IWDG_TIMEOUT, /**< Register update never completed; the watchdog IS already running. */
} ws_iwdg_err_t;
WS_ERROR_TYPE(ws_iwdg_err_t, ws_iwdg_error_t);

typedef struct {
    uint32_t timeout_ms; /**< Nominal time without a feed before reset (LSI = 32 kHz). */
} ws_iwdg_cfg_t;

/** @brief Start the watchdog and load the timeout. Irreversible until the next reset. */
ws_iwdg_error_t ws_iwdg_start(const ws_iwdg_cfg_t *cfg);

/** @brief Restart the countdown. Harmless if the watchdog was never started. */
void ws_iwdg_feed(void);

#if defined(WS_HAL_STM32F7_HOST_FAKE)
typedef struct {
    bool running;
    bool expired; /**< Set when the countdown ran out (target would have reset). */
    uint32_t timeout_ms;
    uint32_t elapsed_ms;
    uint32_t feed_count;
} ws_iwdg_fake_state_t;

void ws_iwdg_fake_reset(void);
void ws_iwdg_fake_advance_ms(uint32_t ms);
void ws_iwdg_fake_get_state(ws_iwdg_fake_state_t *out);
#endif /* WS_HAL_STM32F7_HOST_FAKE */

#ifdef __cplusplus
}
#endif

#endif /* WS_WS_HAL_STM32F7_IWDG_H */
