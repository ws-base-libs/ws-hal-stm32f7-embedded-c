/**
 * @file uart_buffered.c
 * @brief ws-hal-stm32f7 UART — TARGET implementation of the interrupt-driven mode.
 *
 * Owns USART1/3/6_IRQHandler. See uart_internal.h for why this is a file of its own.
 */
#if !defined(STM32F746xx) && !defined(STM32F767xx)
#error "ws-hal-stm32f7 target build requires STM32F746xx or STM32F767xx"
#endif

#include "uart_internal.h"

ws_uart_error_t ws_uart_start_buffered(ws_uart_t *uart, const ws_uart_buffers_t *buffers)
{
    if (uart == NULL || !uart->initialized || (unsigned)uart->instance >= WS_UART_INSTANCE_COUNT ||
        buffers == NULL || buffers->rx_buf == NULL || buffers->rx_size < 2u ||
        buffers->tx_buf == NULL || buffers->tx_size < 2u) {
        return WS_ERR(ws_uart_error_t, WS_UART_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "invalid UART handle or buffers", "ws_uart.start_buffered");
    }
    const uintptr_t rx_at = (uintptr_t)buffers->rx_buf;
    const uintptr_t tx_at = (uintptr_t)buffers->tx_buf;
    if ((rx_at <= tx_at) ? (tx_at - rx_at < buffers->rx_size) :
                           (rx_at - tx_at < buffers->tx_size)) {
        return WS_ERR(ws_uart_error_t, WS_UART_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "UART buffers overlap", "ws_uart.start_buffered");
    }
    USART_TypeDef *regs = ws_uart_regs(uart->instance);
    const IRQn_Type irqn = ws_uart_irqn(uart->instance);
    ws_uart_slot_t *slot = &ws_uart_slots[uart->instance];

    NVIC_DisableIRQ(irqn);
    __DSB();
    __ISB();
    regs->CR1 &= ~(USART_CR1_TXEIE | USART_CR1_RXNEIE);
    /* Start clean: what arrived before this call is not part of the stream. */
    regs->RQR = USART_RQR_RXFRQ;
    regs->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NCF | USART_ICR_PECF;
    (void)regs->CR1; /* the writes must have reached the USART before the NVIC is cleared */
    ws_uart_ring_init(&slot->rx, buffers->rx_buf, buffers->rx_size);
    ws_uart_ring_init(&slot->tx, buffers->tx_buf, buffers->tx_size);
    atomic_init(&slot->rx_lost, 0u);
    slot->buffered = true;
    /* Priority 6 (4-bit NVIC: 0..15): safe for bare-metal and below FreeRTOS syscall ceiling (5). */
    NVIC_SetPriority(irqn, 6u);
    NVIC_ClearPendingIRQ(irqn);
    regs->CR1 |= USART_CR1_RXNEIE;
    (void)regs->CR1;
    NVIC_EnableIRQ(irqn); /* last: from here on the ISR changes CR1 too */
    return WS_ERR_OK(ws_uart_error_t);
}

size_t ws_uart_read(ws_uart_t *uart, uint8_t *buf, size_t cap)
{
    if (!ws_uart_is_buffered(uart) || buf == NULL) {
        return 0u;
    }
    size_t n = 0u;
    while (n < cap && ws_uart_ring_take(&ws_uart_slots[uart->instance].rx, &buf[n])) {
        n += 1u;
    }
    return n;
}

ws_uart_error_t ws_uart_send(ws_uart_t *uart, const uint8_t *buf, size_t len)
{
    if (!ws_uart_is_buffered(uart) || (buf == NULL && len > 0u)) {
        return WS_ERR(ws_uart_error_t, WS_UART_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "UART not in buffered mode, or NULL data", "ws_uart.send");
    }
    ws_uart_slot_t *slot = &ws_uart_slots[uart->instance];
    if (ws_uart_ring_free(&slot->tx) < len) {
        return WS_ERR(ws_uart_error_t, WS_UART_TX_FULL, WS_SEVERITY_DEGRADED,
                      "UART send buffer full", "ws_uart.send");
    }
    for (size_t i = 0u; i < len; ++i) {
        (void)ws_uart_ring_put(&slot->tx, buf[i]);
    }
    if (len > 0u) {
        ws_uart_set_txe_irq(ws_uart_regs(uart->instance), true);
    }
    return WS_ERR_OK(ws_uart_error_t);
}

uint32_t ws_uart_take_rx_lost(ws_uart_t *uart)
{
    return ws_uart_is_buffered(uart) ? (uint32_t)atomic_exchange(&ws_uart_slots[uart->instance].rx_lost, 0u) :
                                 0u;
}

static void s_handle_irq(ws_uart_instance_t inst, USART_TypeDef *regs)
{
    ws_uart_slot_t *slot = &ws_uart_slots[inst];
    const uint32_t isr = regs->ISR;
    const bool bad_byte = (isr & (USART_ISR_FE | USART_ISR_NE | USART_ISR_PE)) != 0u;
    /* Clear only what was seen: a flag that came up since then belongs to the next byte. */
    uint32_t seen = 0u;
    seen |= ((isr & USART_ISR_ORE) != 0u) ? USART_ICR_ORECF : 0u;
    seen |= ((isr & USART_ISR_FE) != 0u) ? USART_ICR_FECF : 0u;
    seen |= ((isr & USART_ISR_NE) != 0u) ? USART_ICR_NCF : 0u;
    seen |= ((isr & USART_ISR_PE) != 0u) ? USART_ICR_PECF : 0u;
    if (seen != 0u) {
        regs->ICR = seen;
        atomic_fetch_add(&slot->rx_lost, 1u);
    }
    if ((isr & USART_ISR_RXNE) != 0u) {
        const uint8_t byte = (uint8_t)(regs->RDR & USART_RDR_RDR_Msk);
        if (!bad_byte && !ws_uart_ring_put(&slot->rx, byte)) {
            atomic_fetch_add(&slot->rx_lost, 1u);
        }
    }
    if ((regs->CR1 & USART_CR1_TXEIE) != 0u && (isr & USART_ISR_TXE) != 0u) {
        uint8_t byte = 0u;
        if (ws_uart_ring_take(&slot->tx, &byte)) {
            regs->TDR = byte;
        } else {
            regs->CR1 &= ~USART_CR1_TXEIE;
        }
    }
    /* Read-back barrier prevents Cortex-M7 buffered-write spurious re-entry (ARM AN321). */
    (void)regs->ISR;
}

void USART1_IRQHandler(void)
{
    s_handle_irq(WS_UART_1, USART1);
}

void USART3_IRQHandler(void)
{
    s_handle_irq(WS_UART_3, USART3);
}

void USART6_IRQHandler(void)
{
    s_handle_irq(WS_UART_6, USART6);
}
