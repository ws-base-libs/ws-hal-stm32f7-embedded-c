/**
 * @file system_fake.c
 * @brief ws-hal-stm32f7 SYSTEM — HOST FAKE (tracks interrupt mask and reset requests).
 */
#include <ws/hal/stm32f7/system.h>

static uint32_t s_primask = 0u;
static uint32_t s_save_count = 0u;
static uint32_t s_reset_count = 0u;

uint32_t ws_irq_save(void)
{
    const uint32_t state = s_primask;
    s_primask = 1u;
    s_save_count += 1u;
    return state;
}

void ws_irq_restore(uint32_t state)
{
    s_primask = state;
}

void ws_system_reset(void)
{
    s_reset_count += 1u;
}

void ws_system_fake_reset(void)
{
    s_primask = 0u;
    s_save_count = 0u;
    s_reset_count = 0u;
}

bool ws_system_fake_irq_masked(void)
{
    return s_primask != 0u;
}

uint32_t ws_system_fake_irq_save_count(void)
{
    return s_save_count;
}

uint32_t ws_system_fake_reset_count(void)
{
    return s_reset_count;
}
