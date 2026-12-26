/**
 * @file iwdg_test.c
 * @brief Standalone host tests for ws-hal-stm32f7 IWDG.
 */
#include <stddef.h>
#include <stdio.h>

#include <ws/hal/stm32f7/iwdg.h>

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

int main(void)
{
    ws_iwdg_fake_state_t st = { 0 };
    ws_iwdg_fake_reset();

    ws_iwdg_cfg_t cfg = { .timeout_ms = 0u };
    check(ws_iwdg_start(NULL).code == WS_IWDG_BAD_CONFIG, "NULL cfg rejected");
    check(ws_iwdg_start(&cfg).code == WS_IWDG_BAD_CONFIG, "zero timeout rejected");
    cfg.timeout_ms = WS_IWDG_MAX_TIMEOUT_MS + 1u;
    check(ws_iwdg_start(&cfg).code == WS_IWDG_BAD_CONFIG, "over-range timeout rejected");
    ws_iwdg_fake_get_state(&st);
    check(!st.running, "rejected configs never start the watchdog");

    cfg.timeout_ms = 1000u;
    check(WS_OK(ws_iwdg_start(&cfg)), "1000 ms accepted");
    ws_iwdg_fake_advance_ms(999u);
    ws_iwdg_feed();
    ws_iwdg_fake_advance_ms(999u);
    ws_iwdg_fake_get_state(&st);
    check(st.running && !st.expired, "fed in time never expires");
    ws_iwdg_fake_advance_ms(1u);
    ws_iwdg_fake_get_state(&st);
    check(st.expired, "expires at the timeout without a feed");

    printf("iwdg_test: %d checks, %d failures: %s\n", s_checks, s_failures,
           s_failures == 0 ? "PASS" : "FAIL");
    return s_failures == 0 ? 0 : 1;
}
