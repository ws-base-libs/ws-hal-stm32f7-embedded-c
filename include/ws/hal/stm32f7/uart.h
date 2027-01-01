/**
 * @file uart.h
 * @brief ws-hal-stm32f7 UART — multi-instance UART with bounded timeouts.
 *
 * Includes <ws/hal/stm32f7/gpio.h> and <ws/hal/stm32f7/timebase.h>.
 * Enables peripheral clocks through rcc.h and configures pins through gpio.h;
 * never touches RCC or GPIO registers directly.
 */
#ifndef WS_WS_HAL_STM32F7_UART_H
#define WS_WS_HAL_STM32F7_UART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <ws/error/error.h>
#include <ws/hal/stm32f7/gpio.h>
#include <ws/hal/stm32f7/timebase.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    WS_UART_OK = 0,
    WS_UART_BAD_CONFIG,
    WS_UART_TIMEOUT,
    WS_UART_NO_DATA,
    WS_UART_OVERRUN,
    WS_UART_RX_ERROR,
    WS_UART_TX_FULL,
} ws_uart_err_t;
WS_ERROR_TYPE(ws_uart_err_t, ws_uart_error_t);

typedef enum {
    WS_UART_1 = 0, /**< USART1 (APB2; ST-Link VCP on STM32F746G-DISCO: PA9/PB7 AF7). */
    WS_UART_6, /**< USART6 (APB2; Arduino D1/D0: PC6/PC7 DISCO, PG14/PG9 NUCLEO-F767ZI, AF8). */
    WS_UART_3, /**< USART3 (APB1; ST-Link VCP on NUCLEO-F767ZI: PD8/PD9 AF7). */
} ws_uart_instance_t;

#define WS_UART_INSTANCE_COUNT (WS_UART_3 + 1)

typedef struct {
    ws_uart_instance_t instance;
    uint32_t baud;
    ws_gpio_t tx_pin;
    ws_gpio_t rx_pin;
    uint8_t af;
} ws_uart_cfg_t;

typedef struct {
    ws_uart_instance_t instance;
    bool initialized;
} ws_uart_t;

/**
 * @brief Caller-owned memory for buffered mode. Each holds one byte less than its size (min 2).
 *
 * The two must not overlap, must outlive the buffered mode, and nothing else may touch them
 * meanwhile.
 */
typedef struct {
    uint8_t *rx_buf;
    size_t rx_size;
    uint8_t *tx_buf;
    size_t tx_size;
} ws_uart_buffers_t;

ws_uart_error_t ws_uart_init(ws_uart_t *uart, const ws_uart_cfg_t *cfg);

/**
 * @brief Receive and send through an interrupt, so the main loop may be late without losing bytes.
 *
 * USARTv2 has no FIFO: without this, a byte is lost when the next one arrives before it is read
 * (87 us at 115200 baud). Call after ws_uart_init(); calling ws_uart_init() again ends it. Interrupt
 * priority is 6. In this mode use ws_uart_read() and ws_uart_send(). ws_uart_read_byte() reads the
 * same buffer, and ws_uart_write() first waits for what ws_uart_send() has queued, so the order
 * stays. ws_uart_write() also works with interrupts masked, for a last message before a halt.
 *
 * Starts empty: what arrived before this call is dropped. Using this function links
 * USART1/3/6_IRQHandler, so a program that defines one of those itself cannot use it. Programs that
 * do not call it are not affected.
 *
 * Not for several contexts at once: one context reads, one context sends.
 */
ws_uart_error_t ws_uart_start_buffered(ws_uart_t *uart, const ws_uart_buffers_t *buffers);

/** @brief Take up to @p cap received bytes. Never waits. 0 when empty or not in buffered mode. */
size_t ws_uart_read(ws_uart_t *uart, uint8_t *buf, size_t cap);

/**
 * @brief Queue @p len bytes for sending. Never waits, and never queues only a part.
 *
 * @return WS_UART_TX_FULL when they do not all fit, WS_UART_BAD_CONFIG when not in buffered mode.
 */
ws_uart_error_t ws_uart_send(ws_uart_t *uart, const uint8_t *buf, size_t len);

/** @brief How often received data was lost (full buffer, overrun, line error) since the last call. */
uint32_t ws_uart_take_rx_lost(ws_uart_t *uart);

/**
 * @brief Blocking byte transmit with explicit timeout in milliseconds.
 *
 * Writes up to @p len bytes; if @p out_written is non-NULL, stores the number
 * of bytes actually transmitted before completion or timeout.
 */
ws_uart_error_t ws_uart_write(ws_uart_t *uart, const uint8_t *buf, size_t len, uint32_t timeout_ms,
                              size_t *out_written);

/** @brief Blocking NUL-terminated string transmit with explicit timeout. */
ws_uart_error_t ws_uart_write_str(ws_uart_t *uart, const char *s, uint32_t timeout_ms,
                                  size_t *out_written);

/**
 * @brief Non-blocking single-byte read.
 *
 * Clears STM32F7 USARTv2 ORE/FE/NE/PE flags via ICR so RX cannot wedge on
 * overrun (RM0385 §31.5.6).
 *
 * @return WS_UART_OK when a byte is read into @p out, WS_UART_NO_DATA when
 *         empty, WS_UART_OVERRUN when ORE was latched (cleared; any buffered
 *         byte remains readable on the next call), WS_UART_RX_ERROR when
 *         FE/NE/PE was latched (cleared and corrupted byte discarded), or
 *         WS_UART_BAD_CONFIG on invalid handle/NULL out. In buffered mode only WS_UART_OK or
 *         WS_UART_NO_DATA; ws_uart_take_rx_lost() reports the errors.
 */
ws_uart_error_t ws_uart_read_byte(ws_uart_t *uart, uint8_t *out);

#if defined(WS_HAL_STM32F7_HOST_FAKE)
void ws_uart_fake_reset(void);
size_t ws_uart_fake_take_output(ws_uart_instance_t instance, uint8_t *buf, size_t len);
/** @brief In buffered mode this is the receive interrupt: what does not fit counts as lost. */
void ws_uart_fake_inject_rx(ws_uart_instance_t instance, const uint8_t *buf, size_t len);
void ws_uart_fake_inject_overrun(ws_uart_instance_t instance);
void ws_uart_fake_inject_rx_error(ws_uart_instance_t instance);
/** @brief While stalled, buffered data stays queued, as it does while interrupts are masked. */
void ws_uart_fake_set_tx_stall(ws_uart_instance_t instance, bool stall);
#endif /* WS_HAL_STM32F7_HOST_FAKE */

#ifdef __cplusplus
}
#endif

#endif /* WS_WS_HAL_STM32F7_UART_H */
