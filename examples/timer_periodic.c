/**
 * @file timer_periodic.c
 * @brief Example: 20 ms periodic TIM6 callback (50 Hz AC cycle tick) via ws-hal-stm32f7.
 */
#include <stdint.h>

#include <ws/hal/stm32f7/timer.h>

static void s_on_tick(void *ctx)
{
    uint32_t *ticks = (uint32_t *)ctx;
    *ticks += 1u;
}

int main(void)
{
    uint32_t ticks = 0u;
    const ws_timer_cfg_t cfg = {
        .instance = WS_TIMER_6,
        .period_us = 20000u, /* 20 ms = 1 full 50 Hz mains cycle */
        .tim_clk_hz = 0u, /* auto-query ws_rcc_apb1_tim_hz() */
        .callback = s_on_tick,
        .cb_ctx = &ticks,
    };
    ws_timer_t tim = { 0 };
    if (WS_FAILED(ws_timer_init(&tim, &cfg)) || WS_FAILED(ws_timer_start(&tim))) {
        return 1;
    }
    ws_timer_fake_tick(WS_TIMER_6, 5u);
    (void)ws_timer_stop(&tim);
    return (ticks == 5u) ? 0 : 1;
}
