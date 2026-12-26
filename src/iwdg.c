/**
 * @file iwdg.c
 * @brief ws-hal-stm32f7 IWDG — TARGET implementation (RM0410 §30.3, window disabled).
 */
#if !defined(STM32F746xx) && !defined(STM32F767xx)
#error "ws-hal-stm32f7 target build requires STM32F746xx or STM32F767xx"
#endif

#include "stm32f7xx.h"

#include <stddef.h>

#include <ws/hal/stm32f7/iwdg.h>

#define WS_IWDG_KEY_START (0xCCCCu)
#define WS_IWDG_KEY_UNLOCK (0x5555u)
#define WS_IWDG_KEY_FEED (0xAAAAu)
#define WS_IWDG_LSI_KHZ (32u)
#define WS_IWDG_MAX_COUNTS (4096u)
#define WS_IWDG_MAX_PR (6u) /* LSI / 256 */
#define WS_IWDG_WAIT_LIMIT (1000000UL)

ws_iwdg_error_t ws_iwdg_start(const ws_iwdg_cfg_t *cfg)
{
    if (cfg == NULL || cfg->timeout_ms == 0u || cfg->timeout_ms > WS_IWDG_MAX_TIMEOUT_MS) {
        return WS_ERR(ws_iwdg_error_t, WS_IWDG_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "IWDG timeout out of range", "ws_iwdg.start");
    }

    /* Smallest divider (4 << pr) whose 12-bit counter can hold the timeout. */
    const uint32_t lsi_ticks = cfg->timeout_ms * WS_IWDG_LSI_KHZ;
    uint32_t pr = 0u;
    while (pr < WS_IWDG_MAX_PR && lsi_ticks > (WS_IWDG_MAX_COUNTS * (4u << pr))) {
        pr += 1u;
    }
    const uint32_t div = 4u << pr;
    const uint32_t counts = (lsi_ticks + div - 1u) / div;

    IWDG->KR = WS_IWDG_KEY_START;
    IWDG->KR = WS_IWDG_KEY_UNLOCK;
    IWDG->PR = pr;
    IWDG->RLR = counts - 1u;

    bool updated = false;
    for (uint32_t i = 0u; i < WS_IWDG_WAIT_LIMIT; ++i) {
        if (IWDG->SR == 0u) {
            updated = true;
            break;
        }
    }
    IWDG->KR = WS_IWDG_KEY_FEED;
    if (!updated) {
        return WS_ERR(ws_iwdg_error_t, WS_IWDG_TIMEOUT, WS_SEVERITY_DEGRADED,
                      "IWDG register update timeout", "ws_iwdg.start");
    }
    return WS_ERR_OK(ws_iwdg_error_t);
}

void ws_iwdg_feed(void)
{
    IWDG->KR = WS_IWDG_KEY_FEED;
}
