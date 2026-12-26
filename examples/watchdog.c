/**
 * @file watchdog.c
 * @brief Example: report the reset cause, then feed the IWDG only while healthy.
 */
#include <stdbool.h>

#include <ws/hal/stm32f7/iwdg.h>
#include <ws/hal/stm32f7/rcc.h>

static bool s_system_is_alive(void)
{
    return true; /* replace with a check of every task's progress */
}

int main(void)
{
    const ws_reset_cause_t cause = ws_rcc_take_reset_cause();
    (void)cause; /* log it: WS_RESET_CAUSE_IWDG means the last run hung */

    const ws_iwdg_cfg_t cfg = { .timeout_ms = 1000u };
    if (WS_FAILED(ws_iwdg_start(&cfg))) {
        return 1;
    }
    for (int i = 0; i < 3; ++i) {
        if (s_system_is_alive()) {
            ws_iwdg_feed();
        }
    }
    return 0;
}
