/**
 * @file timer.c
 * @brief ws-hal-stm32f7 TIMER — TARGET implementation over basic timers TIM6 / TIM7.
 *
 * Verified against STM32F746xx RM0385 §29 and STM32F76xxx RM0410 §30:
 *   - 16-bit PSC (0..65535) and 16-bit ARR (1..65535) on APB1 timer clock.
 *   - Prefers an exact integer divisor of total timer ticks for zero drift.
 *   - Clears UIF with Cortex-M7 read-back barrier (ARM AN321) before callback.
 *   - Leaves timer stopped after ws_timer_init() (default-off safety).
 */
#if !defined(STM32F746xx) && !defined(STM32F767xx)
#error "ws-hal-stm32f7 target build requires STM32F746xx or STM32F767xx"
#endif

#include "stm32f7xx.h"

#include <stddef.h>

#include <ws/hal/stm32f7/timer.h>

#define WS_TIMER_MAX_CLK_HZ (216000000UL)
#define WS_TIMER_MAX_REG16 (65536ULL)

typedef struct {
    ws_timer_cb_t cb;
    void *ctx;
} s_timer_slot_t;

static volatile s_timer_slot_t s_slots[WS_TIMER_INSTANCE_COUNT];

static TIM_TypeDef *s_tim_regs(ws_timer_instance_t inst)
{
    switch (inst) {
    case WS_TIMER_6:
        return TIM6;
    case WS_TIMER_7:
        return TIM7;
    default:
        return NULL;
    }
}

static IRQn_Type s_tim_irqn(ws_timer_instance_t inst)
{
    return (inst == WS_TIMER_6) ? TIM6_DAC_IRQn : TIM7_IRQn;
}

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

    /* Search for an exact divisor first (zero cumulative period drift). */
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

    TIM_TypeDef *regs = s_tim_regs(cfg->instance);
    const IRQn_Type irqn = s_tim_irqn(cfg->instance);

    NVIC_DisableIRQ(irqn);
    __DSB();
    __ISB();
    regs->CR1 = 0u;
    regs->DIER = 0u;
    regs->PSC = psc;
    regs->ARR = arr;
    regs->CNT = 0u;
    regs->EGR = TIM_EGR_UG; /* latch PSC/ARR immediately */
    regs->SR = 0u; /* clear UG-induced UIF */
    (void)regs->SR;
    /* Priority 6 (4-bit NVIC: 0..15): safe for bare-metal and below FreeRTOS syscall ceiling (5). */
    NVIC_SetPriority(irqn, 6u);
    NVIC_ClearPendingIRQ(irqn);

    s_slots[(unsigned)cfg->instance].cb = cfg->callback;
    s_slots[(unsigned)cfg->instance].ctx = cfg->cb_ctx;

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

    TIM_TypeDef *regs = s_tim_regs(tim->instance);
    const IRQn_Type irqn = s_tim_irqn(tim->instance);

    NVIC_DisableIRQ(irqn);
    __DSB();
    __ISB();
    regs->CR1 = 0u;
    regs->CNT = 0u;
    regs->SR = 0u;
    (void)regs->SR;
    regs->DIER = TIM_DIER_UIE;
    NVIC_ClearPendingIRQ(irqn);
    NVIC_EnableIRQ(irqn);
    regs->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

    tim->running = true;
    return WS_ERR_OK(ws_timer_error_t);
}

ws_timer_error_t ws_timer_stop(ws_timer_t *tim)
{
    if (tim == NULL || !tim->initialized || (unsigned)tim->instance >= WS_TIMER_INSTANCE_COUNT) {
        return WS_ERR(ws_timer_error_t, WS_TIMER_NOT_INIT, WS_SEVERITY_RECOVERABLE,
                      "timer handle not initialized", "ws_timer.stop");
    }

    TIM_TypeDef *regs = s_tim_regs(tim->instance);
    const IRQn_Type irqn = s_tim_irqn(tim->instance);

    regs->CR1 = 0u;
    regs->DIER = 0u;
    regs->SR = 0u;
    (void)regs->SR;
    NVIC_DisableIRQ(irqn);
    __DSB();
    __ISB();
    NVIC_ClearPendingIRQ(irqn);

    tim->running = false;
    return WS_ERR_OK(ws_timer_error_t);
}

bool ws_timer_is_running(const ws_timer_t *tim)
{
    return (tim != NULL) && tim->initialized && tim->running;
}

static void s_handle_irq(ws_timer_instance_t inst, TIM_TypeDef *regs)
{
    if ((regs->SR & TIM_SR_UIF) != 0u) {
        regs->SR = ~TIM_SR_UIF;
        /* Read-back barrier prevents Cortex-M7 buffered-write spurious re-entry (ARM AN321). */
        (void)regs->SR;
        const ws_timer_cb_t cb = s_slots[(unsigned)inst].cb;
        void *const ctx = s_slots[(unsigned)inst].ctx;
        if (cb != NULL) {
            cb(ctx);
        }
    }
}

void TIM6_DAC_IRQHandler(void)
{
    s_handle_irq(WS_TIMER_6, TIM6);
}

void TIM7_IRQHandler(void)
{
    s_handle_irq(WS_TIMER_7, TIM7);
}
