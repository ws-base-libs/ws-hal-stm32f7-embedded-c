/**
 * @file timer_fake.c
 * @brief ws-hal-stm32f7 TIMER — HOST FAKE (steerable TIM6 / TIM7 periodic callbacks).
 */
#include <stddef.h>
#include <string.h>

#include <ws/hal/stm32f7/timer.h>

#define WS_TIMER_MAX_CLK_HZ (216000000UL)
#define WS_TIMER_MAX_REG16 (65536ULL)

typedef struct {
    ws_timer_fake_state_t st;
    ws_timer_cb_t cb;
    void *ctx;
    uint64_t accum_us;
} s_timer_fake_slot_t;

static s_timer_fake_slot_t s_timers[WS_TIMER_INSTANCE_COUNT];

static ws_rcc_periph_t s_tim_rcc_periph(ws_timer_instance_t inst)
{
    return (inst == WS_TIMER_6) ? WS_RCC_PERIPH_TIM6 : WS_RCC_PERIPH_TIM7;
}

static bool s_derive_psc_arr(uint32_t clk_hz, uint32_t period_us, uint32_t *out_psc,
                             uint32_t *out_arr)
{
    if (clk_hz == 0u || clk_hz > WS_TIMER_MAX_CLK_HZ || period_us == 0u) {
        return false;
    }

    const uint64_t num = (uint64_t)clk_hz * (uint64_t)period_us;
    const uint64_t total_ticks = (num + 500000ULL) / 1000000ULL;
    if (total_ticks < 2ULL) {
        return false;
    }

    const uint64_t min_div = (total_ticks + WS_TIMER_MAX_REG16 - 1ULL) / WS_TIMER_MAX_REG16;
    if (min_div == 0ULL || min_div > WS_TIMER_MAX_REG16) {
        return false;
    }

    uint64_t chosen_div = 0ULL;
    for (uint64_t d = min_div; d <= WS_TIMER_MAX_REG16; ++d) {
        if ((total_ticks % d) == 0ULL) {
            const uint64_t counts = total_ticks / d;
            if (counts >= 2ULL && counts <= WS_TIMER_MAX_REG16) {
                chosen_div = d;
                break;
            }
        }
    }

    if (chosen_div == 0ULL) {
        chosen_div = min_div;
    }

    const uint64_t counts = (total_ticks + (chosen_div / 2ULL)) / chosen_div;
    if (counts < 2ULL || counts > WS_TIMER_MAX_REG16) {
        return false;
    }

    *out_psc = (uint32_t)(chosen_div - 1ULL);
    *out_arr = (uint32_t)(counts - 1ULL);
    return true;
}

ws_timer_error_t ws_timer_init(ws_timer_t *tim, const ws_timer_cfg_t *cfg)
{
    if (tim == NULL || cfg == NULL || (unsigned)cfg->instance >= WS_TIMER_INSTANCE_COUNT) {
        return WS_ERR(ws_timer_error_t, WS_TIMER_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "invalid timer handle or instance", "ws_timer.init");
    }

    const uint32_t clk_hz = (cfg->tim_clk_hz != 0u) ? cfg->tim_clk_hz : ws_rcc_apb1_tim_hz();
    uint32_t psc = 0u;
    uint32_t arr = 0u;
    if (!s_derive_psc_arr(clk_hz, cfg->period_us, &psc, &arr)) {
        return WS_ERR(ws_timer_error_t, WS_TIMER_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "underivable TIM6/TIM7 PSC/ARR for period_us", "ws_timer.init");
    }

    if (WS_FAILED(ws_rcc_enable_periph(s_tim_rcc_periph(cfg->instance)))) {
        return WS_ERR(ws_timer_error_t, WS_TIMER_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "RCC failed to enable TIM6/TIM7", "ws_timer.init");
    }

    s_timer_fake_slot_t *slot = &s_timers[(unsigned)cfg->instance];
    slot->st.configured = true;
    slot->st.running = false;
    slot->st.period_us = cfg->period_us;
    slot->st.psc = psc;
    slot->st.arr = arr;
    slot->st.tick_count = 0u;
    slot->cb = cfg->callback;
    slot->ctx = cfg->cb_ctx;
    slot->accum_us = 0u;

    tim->instance = cfg->instance;
    tim->period_us = cfg->period_us;
    tim->psc = psc;
    tim->arr = arr;
    tim->initialized = true;
    tim->running = false;
    return WS_ERR_OK(ws_timer_error_t);
}

ws_timer_error_t ws_timer_start(ws_timer_t *tim)
{
    if (tim == NULL || !tim->initialized || (unsigned)tim->instance >= WS_TIMER_INSTANCE_COUNT) {
        return WS_ERR(ws_timer_error_t, WS_TIMER_NOT_INIT, WS_SEVERITY_RECOVERABLE,
                      "timer handle not initialized", "ws_timer.start");
    }

    s_timer_fake_slot_t *slot = &s_timers[(unsigned)tim->instance];
    slot->st.running = true;
    slot->accum_us = 0u;
    tim->running = true;
    return WS_ERR_OK(ws_timer_error_t);
}

ws_timer_error_t ws_timer_stop(ws_timer_t *tim)
{
    if (tim == NULL || !tim->initialized || (unsigned)tim->instance >= WS_TIMER_INSTANCE_COUNT) {
        return WS_ERR(ws_timer_error_t, WS_TIMER_NOT_INIT, WS_SEVERITY_RECOVERABLE,
                      "timer handle not initialized", "ws_timer.stop");
    }

    s_timer_fake_slot_t *slot = &s_timers[(unsigned)tim->instance];
    slot->st.running = false;
    slot->accum_us = 0u;
    tim->running = false;
    return WS_ERR_OK(ws_timer_error_t);
}

bool ws_timer_is_running(const ws_timer_t *tim)
{
    return (tim != NULL) && tim->initialized && tim->running;
}

void ws_timer_fake_reset(void)
{
    (void)memset(s_timers, 0, sizeof(s_timers));
}

void ws_timer_fake_tick(ws_timer_instance_t instance, uint32_t count)
{
    if ((unsigned)instance >= WS_TIMER_INSTANCE_COUNT) {
        return;
    }
    s_timer_fake_slot_t *slot = &s_timers[(unsigned)instance];
    for (uint32_t i = 0u; i < count; ++i) {
        if (!slot->st.configured || !slot->st.running) {
            break;
        }
        slot->st.tick_count += 1u;
        if (slot->cb != NULL) {
            slot->cb(slot->ctx);
        }
    }
}

void ws_timer_fake_advance_us(uint64_t delta_us)
{
    for (unsigned i = 0u; i < WS_TIMER_INSTANCE_COUNT; ++i) {
        s_timer_fake_slot_t *slot = &s_timers[i];
        if (!slot->st.configured || !slot->st.running || slot->st.period_us == 0u) {
            continue;
        }
        slot->accum_us += delta_us;
        while (slot->st.running && slot->accum_us >= (uint64_t)slot->st.period_us) {
            slot->accum_us -= (uint64_t)slot->st.period_us;
            slot->st.tick_count += 1u;
            if (slot->cb != NULL) {
                slot->cb(slot->ctx);
            }
        }
    }
}

bool ws_timer_fake_get_state(ws_timer_instance_t instance, ws_timer_fake_state_t *out)
{
    if ((unsigned)instance >= WS_TIMER_INSTANCE_COUNT || out == NULL) {
        return false;
    }
    *out = s_timers[(unsigned)instance].st;
    return true;
}
