/**
 * @file uart_test.c
 * @brief Standalone host tests for ws-hal-stm32f7 UART (multi-instance + timeouts).
 */
#include <stdio.h>
#include <string.h>

#include <ws/hal/stm32f7/system.h>
#include <ws/hal/stm32f7/uart.h>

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

static void test_buffered(ws_uart_t *u, const ws_uart_cfg_t *cfg)
{
    static uint8_t rx[8];
    static uint8_t tx[8];
    const ws_uart_buffers_t bufs = {
        .rx_buf = rx, .rx_size = sizeof(rx), .tx_buf = tx, .tx_size = sizeof(tx)
    };
    uint8_t out[32] = { 0 };
    uint8_t b = 0u;
    size_t n = 0u;

    ws_uart_fake_reset();
    check(WS_OK(ws_uart_init(u, cfg)), "buffered: init");
    check(ws_uart_send(u, out, 1u).code == WS_UART_BAD_CONFIG, "send refused before start");
    check(ws_uart_read(u, out, sizeof(out)) == 0u, "read gives nothing before start");
    ws_uart_buffers_t bad = bufs;
    bad.rx_size = 1u;
    check(ws_uart_start_buffered(u, &bad).code == WS_UART_BAD_CONFIG, "1-byte rx refused");
    bad = bufs;
    bad.tx_buf = NULL;
    check(ws_uart_start_buffered(u, &bad).code == WS_UART_BAD_CONFIG, "NULL tx refused");
    check(WS_OK(ws_uart_start_buffered(u, &bufs)), "start buffered");

    /* Every position of the ring, several times round, with full and empty in between. */
    uint8_t next_in = 0u;
    uint8_t next_out = 0u;
    int wrong = 0;
    for (int round = 0; round < 50; ++round) {
        for (int i = 0; i < (round % 7) + 1; ++i) {
            ws_uart_fake_inject_rx(u->instance, &next_in, 1u);
            ++next_in;
        }
        const size_t got = ws_uart_read(u, out, sizeof(out));
        wrong += (got == (size_t)(round % 7) + 1u) ? 0 : 1;
        for (size_t i = 0u; i < got; ++i) {
            wrong += (out[i] == next_out) ? 0 : 1;
            ++next_out;
        }
    }
    check(wrong == 0, "rx ring keeps every byte in order");
    check(ws_uart_take_rx_lost(u) == 0u, "nothing lost while there is room");

    /* One too many: the oldest stay, the rest counts as lost, once. */
    ws_uart_fake_inject_rx(u->instance, (const uint8_t *)"0123456789", 10u);
    check(ws_uart_take_rx_lost(u) == 3u, "bytes that do not fit are counted");
    check(ws_uart_take_rx_lost(u) == 0u, "the count is taken once");
    check(ws_uart_read(u, out, 3u) == 3u && memcmp(out, "012", 3u) == 0, "partial read");
    check(WS_OK(ws_uart_read_byte(u, &b)) && b == '3', "read_byte shares the buffer");
    check(ws_uart_read(u, out, sizeof(out)) == 3u && memcmp(out, "456", 3u) == 0, "rest");
    check(ws_uart_read_byte(u, &b).code == WS_UART_NO_DATA, "buffered and empty");
    ws_uart_fake_inject_overrun(u->instance);
    ws_uart_fake_inject_rx_error(u->instance);
    check(ws_uart_read_byte(u, &b).code == WS_UART_NO_DATA, "line errors do not block reading");
    check(ws_uart_take_rx_lost(u) == 2u, "line errors are counted");

    /* Sending never waits and never sends half a message. */
    const uint64_t t0 = ws_time_us();
    ws_uart_fake_set_tx_stall(u->instance, true);
    check(WS_OK(ws_uart_send(u, (const uint8_t *)"abcd", 4u)), "queued while stalled");
    check(ws_uart_send(u, (const uint8_t *)"efgh", 4u).code == WS_UART_TX_FULL, "4 do not fit");
    check(WS_OK(ws_uart_send(u, (const uint8_t *)"xyz", 3u)), "exactly full is allowed");
    check(ws_time_us() == t0, "send never waits");
    check(ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 0u, "stalled: nothing out");
    check(ws_uart_write_str(u, "late", 20u, &n).code == WS_UART_TIMEOUT && n == 0u,
          "blocking write still has its timeout");
    ws_uart_fake_set_tx_stall(u->instance, false);
    check(ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 7u &&
              memcmp(out, "abcdxyz", 7u) == 0,
          "queued bytes leave after the stall, without the refused ones");
    check(WS_OK(ws_uart_send(u, NULL, 0u)), "empty send is fine");
    check(ws_uart_send(u, NULL, 1u).code == WS_UART_BAD_CONFIG, "NULL data refused");

    /* The send ring too, in every position: two messages queued, one or both leave. */
    wrong = 0;
    for (int round = 0; round < 40; ++round) {
        const uint8_t msg[3] = { (uint8_t)round, 0u, (uint8_t)(round + 1) };
        ws_uart_fake_set_tx_stall(u->instance, true);
        wrong += WS_OK(ws_uart_send(u, msg, 3u)) ? 0 : 1;
        wrong += WS_OK(ws_uart_send(u, msg, 3u)) ? 0 : 1;
        wrong += (ws_uart_send(u, msg, 2u).code == WS_UART_TX_FULL) ? 0 : 1;
        ws_uart_fake_set_tx_stall(u->instance, false);
        wrong += (ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 6u) ? 0 : 1;
        wrong += (memcmp(out, msg, 3u) == 0 && memcmp(&out[3], msg, 3u) == 0) ? 0 : 1;
    }
    check(wrong == 0, "tx ring keeps its limit and order all the way round");

    /* With interrupts masked nothing leaves by itself, but a blocking write takes it along. */
    const uint32_t mask = ws_irq_save();
    check(WS_OK(ws_uart_send(u, (const uint8_t *)"ab", 2u)), "queued while masked");
    check(ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 0u, "masked: nothing out");
    check(WS_OK(ws_uart_write_str(u, "cd", 20u, &n)) && n == 2u, "blocking write while masked");
    check(ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 4u &&
              memcmp(out, "abcd", 4u) == 0,
          "queued bytes first, then the blocking ones");
    check(WS_OK(ws_uart_send(u, (const uint8_t *)"1234567", 7u)), "fill it while masked");
    ws_irq_restore(mask);
    check(WS_OK(ws_uart_send(u, (const uint8_t *)"8", 1u)), "unmasked, it empties by itself");
    check(ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 8u, "and all of it leaves");

    /* Starting again is a clean start; the smallest buffers hold one byte. */
    ws_uart_fake_inject_rx(u->instance, (const uint8_t *)"old", 3u);
    ws_uart_fake_inject_overrun(u->instance);
    bad = bufs;
    bad.tx_buf = &rx[4];
    check(ws_uart_start_buffered(u, &bad).code == WS_UART_BAD_CONFIG, "overlap refused");
    ws_uart_buffers_t tiny = bufs;
    tiny.rx_size = 2u;
    tiny.tx_size = 2u;
    check(WS_OK(ws_uart_start_buffered(u, &tiny)), "start again, 2-byte buffers");
    check(ws_uart_read(u, out, sizeof(out)) == 0u && ws_uart_take_rx_lost(u) == 0u, "starts empty");
    ws_uart_fake_inject_rx(u->instance, (const uint8_t *)"xy", 2u);
    check(ws_uart_read(u, out, sizeof(out)) == 1u && out[0] == 'x', "holds one byte");
    check(ws_uart_take_rx_lost(u) == 1u, "and counts the other");
    check(ws_uart_send(u, out, 2u).code == WS_UART_TX_FULL, "two bytes never fit");
    check(WS_OK(ws_uart_send(u, out, 1u)), "one does");
    (void)ws_uart_fake_take_output(u->instance, out, sizeof(out));

    /* Back to polled, with something still queued: it is gone. */
    ws_uart_fake_set_tx_stall(u->instance, true);
    check(WS_OK(ws_uart_send(u, out, 1u)), "one byte stuck");
    check(WS_OK(ws_uart_init(u, cfg)), "init again");
    ws_uart_fake_set_tx_stall(u->instance, false);
    check(ws_uart_fake_take_output(u->instance, out, sizeof(out)) == 0u, "init drops the queue");
    check(ws_uart_send(u, out, 1u).code == WS_UART_BAD_CONFIG, "init ends buffered mode");
    ws_uart_fake_inject_rx(u->instance, (const uint8_t *)"p", 1u);
    check(WS_OK(ws_uart_read_byte(u, &b)) && b == 'p', "polled reading works again");
    check(WS_OK(ws_uart_write_str(u, "q", 20u, &n)) && n == 1u, "polled writing too");
}

int main(void)
{
    ws_rcc_fake_reset();
    ws_gpio_fake_reset();
    ws_timebase_fake_reset();
    ws_uart_fake_reset();

    const ws_uart_cfg_t cfg1 = {
        .instance = WS_UART_1,
        .baud = 115200u,
        .tx_pin = { .port = WS_GPIO_PORT_A, .pin = 9u },
        .rx_pin = { .port = WS_GPIO_PORT_B, .pin = 7u },
        .af = 7u,
    };
    const ws_uart_cfg_t cfg6 = {
        .instance = WS_UART_6,
        .baud = 115200u,
        .tx_pin = { .port = WS_GPIO_PORT_C, .pin = 6u },
        .rx_pin = { .port = WS_GPIO_PORT_C, .pin = 7u },
        .af = 8u,
    };
    const ws_uart_cfg_t cfg3 = {
        .instance = WS_UART_3,
        .baud = 115200u,
        .tx_pin = { .port = WS_GPIO_PORT_D, .pin = 8u },
        .rx_pin = { .port = WS_GPIO_PORT_D, .pin = 9u },
        .af = 7u,
    };

    ws_uart_t u1 = { 0 };
    ws_uart_t u6 = { 0 };
    ws_uart_t u3 = { 0 };
    check(WS_OK(ws_uart_init(&u1, &cfg1)), "USART1 init ok");
    check(WS_OK(ws_uart_init(&u6, &cfg6)), "USART6 init ok");
    check(WS_OK(ws_uart_init(&u3, &cfg3)), "USART3 init ok");
    check(ws_rcc_fake_periph_enabled(WS_RCC_PERIPH_USART1), "USART1 clock enabled via rcc");
    check(ws_rcc_fake_periph_enabled(WS_RCC_PERIPH_USART6), "USART6 clock enabled via rcc");
    check(ws_rcc_fake_periph_enabled(WS_RCC_PERIPH_USART3), "USART3 clock enabled via rcc");

    /* Write & capture per instance independently. */
    size_t n1 = 0u;
    size_t n6 = 0u;
    size_t n3 = 0u;
    check(WS_OK(ws_uart_write_str(&u1, "hello1\n", 100u, &n1)) && n1 == 7u, "USART1 write_str ok");
    check(WS_OK(ws_uart_write_str(&u6, "hello6\n", 100u, &n6)) && n6 == 7u, "USART6 write_str ok");
    check(WS_OK(ws_uart_write_str(&u3, "hello3\n", 100u, &n3)) && n3 == 7u, "USART3 write_str ok");

    uint8_t cap[32] = { 0 };
    size_t got = ws_uart_fake_take_output(WS_UART_1, cap, sizeof(cap));
    check(got == 7u && memcmp(cap, "hello1\n", 7u) == 0, "USART1 output isolated");
    got = ws_uart_fake_take_output(WS_UART_6, cap, sizeof(cap));
    check(got == 7u && memcmp(cap, "hello6\n", 7u) == 0, "USART6 output isolated");
    got = ws_uart_fake_take_output(WS_UART_3, cap, sizeof(cap));
    check(got == 7u && memcmp(cap, "hello3\n", 7u) == 0, "USART3 output isolated");

    /* USART3 sits on APB1 (54 MHz at 216 MHz SYSCLK) while USART1/6 sit on APB2 (108 MHz). */
    const ws_rcc_cfg_t k_216_cfg = {
        .hse_hz = 8000000u,
        .hse_bypass = true,
        .sysclk_hz = 216000000u,
        .apb1_hz = 54000000u,
        .apb2_hz = 108000000u,
    };
    check(WS_OK(ws_rcc_init(&k_216_cfg)), "216 MHz clock init for APB1/APB2 BRR check");
    ws_uart_cfg_t fast_apb2 = cfg1;
    fast_apb2.baud = 4000000u; /* 108 MHz / 4 MHz = 27 >= 16: valid on APB2 */
    check(WS_OK(ws_uart_init(&u1, &fast_apb2)), "4 Mbaud valid on APB2 USART1");
    ws_uart_cfg_t fast_apb1 = cfg3;
    fast_apb1.baud = 4000000u; /* 54 MHz / 4 MHz = 13.5 < 16: rejected on APB1 */
    check(ws_uart_init(&u3, &fast_apb1).code == WS_UART_BAD_CONFIG,
          "4 Mbaud rejected on APB1 USART3 (div < 16)");
    check(WS_OK(ws_uart_init(&u1, &cfg1)), "re-init USART1 at 115200 ok");
    check(WS_OK(ws_uart_init(&u3, &cfg3)), "re-init USART3 at 115200 ok");

    /* Bounded timeout on TX stall. */
    ws_uart_fake_set_tx_stall(WS_UART_1, true);
    const uint64_t t0 = ws_time_us();
    ws_uart_error_t terr = ws_uart_write_str(&u1, "stall", 50u, &n1);
    check(WS_FAILED(terr) && terr.code == WS_UART_TIMEOUT && n1 == 0u, "TX stall returns TIMEOUT");
    check((ws_time_us() - t0) == 50000ULL, "TX stall consumed 50 ms budget");
    ws_uart_fake_set_tx_stall(WS_UART_1, false);

    /* Non-blocking RX returns typed WS_UART_NO_DATA when empty, WS_UART_OK on data. */
    uint8_t rx_byte = 0u;
    check(ws_uart_read_byte(&u1, &rx_byte).code == WS_UART_NO_DATA, "empty RX -> WS_UART_NO_DATA");
    const uint8_t sample[] = { 'O', 'K' };
    ws_uart_fake_inject_rx(WS_UART_1, sample, sizeof(sample));
    check(WS_OK(ws_uart_read_byte(&u1, &rx_byte)) && rx_byte == 'O', "RX byte 1 ok");
    check(WS_OK(ws_uart_read_byte(&u1, &rx_byte)) && rx_byte == 'K', "RX byte 2 ok");
    check(ws_uart_read_byte(&u1, &rx_byte).code == WS_UART_NO_DATA, "RX drained -> NO_DATA");

    /* Overrun (ORE) reports WS_UART_OVERRUN, clears latch, and preserves queued byte. */
    const uint8_t post_ore[] = { 'Z' };
    ws_uart_fake_inject_rx(WS_UART_1, post_ore, sizeof(post_ore));
    ws_uart_fake_inject_overrun(WS_UART_1);
    check(ws_uart_read_byte(&u1, &rx_byte).code == WS_UART_OVERRUN, "ORE reports WS_UART_OVERRUN");
    check(WS_OK(ws_uart_read_byte(&u1, &rx_byte)) && rx_byte == 'Z',
          "RX unblocked after ORE clear");

    /* Framing/noise/parity error clears latch and discards corrupted byte. */
    const uint8_t bad_and_good[] = { 0xFFu, 'A' };
    ws_uart_fake_inject_rx(WS_UART_1, bad_and_good, sizeof(bad_and_good));
    ws_uart_fake_inject_rx_error(WS_UART_1);
    check(ws_uart_read_byte(&u1, &rx_byte).code == WS_UART_RX_ERROR,
          "FE/NE/PE reports WS_UART_RX_ERROR");
    check(WS_OK(ws_uart_read_byte(&u1, &rx_byte)) && rx_byte == 'A',
          "subsequent valid byte readable after RX error");

    /* Validation rejections. */
    ws_uart_cfg_t bad = cfg1;
    bad.baud = 0u;
    check(ws_uart_init(&u1, &bad).code == WS_UART_BAD_CONFIG, "baud 0 rejected");
    ws_uart_t uninit = { 0 };
    check(ws_uart_read_byte(&uninit, &rx_byte).code == WS_UART_BAD_CONFIG,
          "uninit handle rejected");

    test_buffered(&u3, &cfg3);
    /* One UART buffered, another polled, at the same time. */
    static uint8_t rx3[8];
    static uint8_t tx3[8];
    const ws_uart_buffers_t bufs3 = {
        .rx_buf = rx3, .rx_size = sizeof(rx3), .tx_buf = tx3, .tx_size = sizeof(tx3)
    };
    check(WS_OK(ws_uart_init(&u1, &cfg1)), "USART1 polled");
    check(WS_OK(ws_uart_start_buffered(&u3, &bufs3)), "USART3 buffered");
    ws_uart_fake_inject_rx(WS_UART_1, (const uint8_t *)"1", 1u);
    ws_uart_fake_inject_rx(WS_UART_3, (const uint8_t *)"3", 1u);
    check(WS_OK(ws_uart_read_byte(&u1, &rx_byte)) && rx_byte == '1', "USART1 keeps its byte");
    check(ws_uart_read(&u3, cap, sizeof(cap)) == 1u && cap[0] == '3', "USART3 keeps its byte");
    check(ws_uart_send(&u1, cap, 1u).code == WS_UART_BAD_CONFIG, "USART1 is not buffered");

    printf("uart_test: %d checks, %d failures: %s\n", s_checks, s_failures,
           s_failures == 0 ? "PASS" : "FAIL");
    return s_failures == 0 ? 0 : 1;
}
