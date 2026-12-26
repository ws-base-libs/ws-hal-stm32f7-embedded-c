/**
 * @file iwdg_fake.c
 * @brief ws-hal-stm32f7 IWDG — HOST FAKE (steerable countdown).
 */
#include <stddef.h>

#include <ws/hal/stm32f7/iwdg.h>

static ws_iwdg_fake_state_t s_iwdg;

ws_iwdg_error_t ws_iwdg_start(const ws_iwdg_cfg_t *cfg)
{
    if (cfg == NULL || cfg->timeout_ms == 0u || cfg->timeout_ms > WS_IWDG_MAX_TIMEOUT_MS) {
        return WS_ERR(ws_iwdg_error_t, WS_IWDG_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "IWDG timeout out of range", "ws_iwdg.start");
    }
    s_iwdg.running = true;
    s_iwdg.timeout_ms = cfg->timeout_ms;
    s_iwdg.elapsed_ms = 0u;
    return WS_ERR_OK(ws_iwdg_error_t);
}

void ws_iwdg_feed(void)
{
    s_iwdg.feed_count += 1u;
    s_iwdg.elapsed_ms = 0u;
}

void ws_iwdg_fake_reset(void)
{
    s_iwdg = (ws_iwdg_fake_state_t){ 0 };
}

void ws_iwdg_fake_advance_ms(uint32_t ms)
{
    if (!s_iwdg.running) {
        return;
    }
    s_iwdg.elapsed_ms =
        (ms > (UINT32_MAX - s_iwdg.elapsed_ms)) ? UINT32_MAX : (s_iwdg.elapsed_ms + ms);
    if (s_iwdg.elapsed_ms >= s_iwdg.timeout_ms) {
        s_iwdg.expired = true;
    }
}

void ws_iwdg_fake_get_state(ws_iwdg_fake_state_t *out)
{
    if (out != NULL) {
        *out = s_iwdg;
    }
}
