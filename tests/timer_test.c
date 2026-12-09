/**
 * @file timer_test.c
 * @brief Standalone host tests for ws-hal-stm32f7 TIMER (TIM6 / TIM7).
 */
#include <stdio.h>

#include <ws/hal/stm32f7/timer.h>

static int s_checks = 0;
static int s_failures = 0;

static void check(int cond, const char *desc)
{
    s_checks++;
    if (!cond) {
        s_failures++;
        fprintf(stderr, "FAIL: %s\n", desc);
    }
}

static void s_count_cb(void *ctx)
{
    uint32_t *n = (uint32_t *)ctx;
    *n += 1u;
}

int main(void)
{
    ws_rcc_fake_reset();
    ws_timer_fake_reset();

    /* Configure 216 MHz NUCLEO-F767ZI clock tree (APB1 tim clk = 108 MHz). */
    const ws_rcc_cfg_t rcc_cfg = {
        .hse_hz = 8000000u,
        .hse_bypass = true,
        .sysclk_hz = 216000000u,
        .apb1_hz = 54000000u,
        .apb2_hz = 108000000u,
    };
    check(WS_OK(ws_rcc_init(&rcc_cfg)), "rcc 216 MHz init ok");

    /* TIM6 at 20 ms (20,000 us = 1 full 50 Hz mains cycle -> exact 108 MHz / 36 / 60000). */
    uint32_t t6_ticks = 0u;
    const ws_timer_cfg_t cfg6 = {
        .instance = WS_TIMER_6,
        .period_us = 20000u,
        .tim_clk_hz = 0u,
        .callback = s_count_cb,
        .cb_ctx = &t6_ticks,
    };
    ws_timer_t tim6 = { 0 };
    check(WS_OK(ws_timer_init(&tim6, &cfg6)), "TIM6 20 ms init ok");
    check(ws_rcc_fake_periph_enabled(WS_RCC_PERIPH_TIM6), "TIM6 RCC clock enabled");
    check(!ws_timer_is_running(&tim6), "TIM6 starts STOPPED after init (default-off)");

    /* Verify exact zero-drift PSC/ARR derivation: (psc+1)*(arr+1) == 2,160,000 ticks. */
    const uint64_t actual_ticks = (uint64_t)(tim6.psc + 1u) * (uint64_t)(tim6.arr + 1u);
    check(actual_ticks == 2160000ULL, "TIM6 20 ms derives exact 2,160,000 ticks (zero drift)");

    /* Ticking while stopped must NOT invoke callback. */
    ws_timer_fake_tick(WS_TIMER_6, 5u);
    check(t6_ticks == 0u, "stopped timer ignores fake ticks");

    /* Start -> advance 100 ms (5 ticks) -> stop -> verify isolation. */
    check(WS_OK(ws_timer_start(&tim6)), "TIM6 start ok");
    check(ws_timer_is_running(&tim6), "TIM6 reports running");
    ws_timer_fake_advance_us(100000ULL);
    check(t6_ticks == 5u, "100 ms advance fires 5 x 20 ms callbacks");

    ws_timer_fake_tick(WS_TIMER_6, 3u);
    check(t6_ticks == 8u, "fake_tick fires 3 additional callbacks");

    check(WS_OK(ws_timer_stop(&tim6)), "TIM6 stop ok");
    check(!ws_timer_is_running(&tim6), "TIM6 stopped after ws_timer_stop");
    ws_timer_fake_advance_us(200000ULL);
    check(t6_ticks == 8u, "stopped timer fires zero callbacks on advance");

    /* TIM7 independent instance at 1000 us (1 ms). */
    uint32_t t7_ticks = 0u;
    const ws_timer_cfg_t cfg7 = {
        .instance = WS_TIMER_7,
        .period_us = 1000u,
        .tim_clk_hz = 0u,
        .callback = s_count_cb,
        .cb_ctx = &t7_ticks,
    };
    ws_timer_t tim7 = { 0 };
    check(WS_OK(ws_timer_init(&tim7, &cfg7)), "TIM7 1 ms init ok");
    check(ws_rcc_fake_periph_enabled(WS_RCC_PERIPH_TIM7), "TIM7 RCC clock enabled");
    check(WS_OK(ws_timer_start(&tim7)), "TIM7 start ok");
    ws_timer_fake_advance_us(3500ULL);
    check(t7_ticks == 3u && t6_ticks == 8u, "TIM7 fires 3x in 3.5 ms while TIM6 stays stopped");
    ws_timer_fake_advance_us(500ULL);
    check(t7_ticks == 4u, "remainder 500 us + 500 us triggers 4th TIM7 tick");

    ws_timer_fake_state_t st = { 0 };
    check(ws_timer_fake_get_state(WS_TIMER_7, &st) && st.configured && st.running &&
              st.tick_count == 4u,
          "fake_get_state reports accurate TIM7 state");

    /* Error rejections. */
    check(ws_timer_init(NULL, &cfg6).code == WS_TIMER_BAD_CONFIG, "NULL handle rejected");
    check(ws_timer_init(&tim6, NULL).code == WS_TIMER_BAD_CONFIG, "NULL cfg rejected");
    ws_timer_cfg_t bad = cfg6;
    bad.period_us = 0u;
    check(ws_timer_init(&tim6, &bad).code == WS_TIMER_BAD_CONFIG, "period_us=0 rejected");
    bad = cfg6;
    bad.period_us = 50000000u; /* 50 s > 16-bit PSC * 16-bit ARR @ 108 MHz (~39.7 s max) */
    check(ws_timer_init(&tim6, &bad).code == WS_TIMER_BAD_CONFIG, "overflowing period rejected");
    ws_timer_t uninit = { 0 };
    check(ws_timer_start(&uninit).code == WS_TIMER_NOT_INIT, "start on uninit rejected");
    check(ws_timer_stop(&uninit).code == WS_TIMER_NOT_INIT, "stop on uninit rejected");

    printf("timer_test: %d checks, %d failures: %s\n", s_checks, s_failures,
           s_failures == 0 ? "PASS" : "FAIL");
    return s_failures == 0 ? 0 : 1;
}
