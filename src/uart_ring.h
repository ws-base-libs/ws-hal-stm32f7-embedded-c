/**
 * @file uart_ring.h
 * @brief Byte ring between one producer and one consumer, one of which may be an ISR.
 *
 * Private to this library. The target driver and the host fake share it, so the host tests cover
 * the code that runs on the chip. Lock-free: the producer alone moves head, the consumer tail.
 */
#ifndef WS_HAL_STM32F7_UART_RING_H
#define WS_HAL_STM32F7_UART_RING_H

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t *buf;
    size_t size; /**< One slot stays empty, so it holds size - 1 bytes. */
    atomic_size_t head;
    atomic_size_t tail;
} ws_uart_ring_t;

static inline void ws_uart_ring_init(ws_uart_ring_t *r, uint8_t *buf, size_t size)
{
    r->buf = buf;
    r->size = size;
    atomic_init(&r->head, 0u);
    atomic_init(&r->tail, 0u);
}

static inline size_t ws_uart_ring_next(const ws_uart_ring_t *r, size_t i)
{
    return (i + 1u == r->size) ? 0u : i + 1u;
}

/** Producer only. */
static inline bool ws_uart_ring_put(ws_uart_ring_t *r, uint8_t byte)
{
    const size_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    const size_t next = ws_uart_ring_next(r, head);
    if (next == atomic_load_explicit(&r->tail, memory_order_acquire)) {
        return false;
    }
    r->buf[head] = byte;
    atomic_store_explicit(&r->head, next, memory_order_release);
    return true;
}

/** Consumer only. */
static inline bool ws_uart_ring_take(ws_uart_ring_t *r, uint8_t *out)
{
    const size_t tail = atomic_load_explicit(&r->tail, memory_order_relaxed);
    if (tail == atomic_load_explicit(&r->head, memory_order_acquire)) {
        return false;
    }
    *out = r->buf[tail];
    atomic_store_explicit(&r->tail, ws_uart_ring_next(r, tail), memory_order_release);
    return true;
}

/** Producer only: a later call can only find more room. */
static inline size_t ws_uart_ring_free(ws_uart_ring_t *r)
{
    const size_t head = atomic_load_explicit(&r->head, memory_order_relaxed);
    const size_t tail = atomic_load_explicit(&r->tail, memory_order_acquire);
    return (tail > head) ? tail - head - 1u : r->size - head + tail - 1u;
}

static inline bool ws_uart_ring_is_empty(ws_uart_ring_t *r)
{
    return atomic_load_explicit(&r->head, memory_order_acquire) ==
           atomic_load_explicit(&r->tail, memory_order_acquire);
}

#endif /* WS_HAL_STM32F7_UART_RING_H */
