/**
 * @file uart_internal.h
 * @brief What uart.c (polled) and uart_buffered.c (interrupts) share. Target only, private.
 *
 * The interrupt handlers live in uart_buffered.c alone, so a program that never starts the buffered
 * mode does not link them and may define its own.
 */
#ifndef WS_HAL_STM32F7_UART_INTERNAL_H
#define WS_HAL_STM32F7_UART_INTERNAL_H

#include "stm32f7xx.h"

#include <ws/hal/stm32f7/system.h>
#include <ws/hal/stm32f7/uart.h>

#include "uart_ring.h"

typedef struct {
    volatile bool buffered;
    ws_uart_ring_t rx; /**< ISR puts, caller takes. */
    ws_uart_ring_t tx; /**< Caller puts; the ISR takes while TXEIE is set, else ws_uart_write(). */
    atomic_uint_fast32_t rx_lost;
} ws_uart_slot_t;

extern ws_uart_slot_t ws_uart_slots[WS_UART_INSTANCE_COUNT];

static inline bool ws_uart_is_buffered(const ws_uart_t *uart)
{
    return uart != NULL && uart->initialized && (unsigned)uart->instance < WS_UART_INSTANCE_COUNT &&
           ws_uart_slots[uart->instance].buffered;
}

static inline USART_TypeDef *ws_uart_regs(ws_uart_instance_t inst)
{
    switch (inst) {
    case WS_UART_1:
        return USART1;
    case WS_UART_3:
        return USART3;
    case WS_UART_6:
        return USART6;
    default:
        return NULL;
    }
}

static inline IRQn_Type ws_uart_irqn(ws_uart_instance_t inst)
{
    switch (inst) {
    case WS_UART_1:
        return USART1_IRQn;
    case WS_UART_3:
        return USART3_IRQn;
    case WS_UART_6:
    default:
        return USART6_IRQn;
    }
}

/** CR1 is also changed by the ISR, so a change from outside must not be interrupted. */
static inline void ws_uart_set_txe_irq(USART_TypeDef *regs, bool on)
{
    const uint32_t state = ws_irq_save();
    if (on) {
        regs->CR1 |= USART_CR1_TXEIE;
    } else {
        regs->CR1 &= ~USART_CR1_TXEIE;
        (void)regs->CR1;
    }
    ws_irq_restore(state);
}

#endif /* WS_HAL_STM32F7_UART_INTERNAL_H */
