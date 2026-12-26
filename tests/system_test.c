/**
 * @file system_test.c
 * @brief Standalone host tests for ws-hal-stm32f7 SYSTEM (interrupt masking, reset).
 */
#include <stdio.h>

#include <ws/hal/stm32f7/system.h>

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
    ws_system_fake_reset();
    check(!ws_system_fake_irq_masked(), "interrupts start enabled");

    const uint32_t outer = ws_irq_save();
    check(ws_system_fake_irq_masked(), "save masks interrupts");
    const uint32_t inner = ws_irq_save();
    ws_irq_restore(inner);
    check(ws_system_fake_irq_masked(), "inner restore keeps the outer mask");
    ws_irq_restore(outer);
    check(!ws_system_fake_irq_masked(), "outer restore re-enables interrupts");
    check(ws_system_fake_irq_save_count() == 2u, "both saves counted");

    ws_system_reset();
    check(ws_system_fake_reset_count() == 1u, "reset request recorded");

    printf("system_test: %d checks, %d failures: %s\n", s_checks, s_failures,
           s_failures == 0 ? "PASS" : "FAIL");
    return s_failures == 0 ? 0 : 1;
}
