/**
 * @file io_spi_test.c
 * @brief Standalone host tests for the ws-io SPI adapter.
 */
#include <stdio.h>
#include <string.h>

#include <ws/hal/stm32f7/io_spi.h>
#include <ws/hal/stm32f7/timebase.h>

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

static const ws_gpio_t k_cs_a = { .port = WS_GPIO_PORT_D, .pin = 14u };
static const ws_gpio_t k_cs_b = { .port = WS_GPIO_PORT_D, .pin = 15u };

static uint32_t edges(ws_gpio_t pin)
{
    ws_gpio_fake_pin_state_t st = { 0 };
    (void)ws_gpio_fake_get_pin_state(pin.port, pin.pin, &st);
    return st.rising_edges + st.falling_edges;
}

static bool level(ws_gpio_t pin)
{
    ws_gpio_fake_pin_state_t st = { 0 };
    return ws_gpio_fake_get_pin_state(pin.port, pin.pin, &st) && st.configured && st.level;
}

typedef struct {
    uint32_t transfers;
    uint32_t a_low;
    uint32_t b_low;
    uint32_t cost_us;
    uint32_t last_timeout_ms;
} watch_t;

/* Runs inside every transfer: the only moment chip select can be observed. */
static void on_transfer(void *ctx, uint32_t timeout_ms)
{
    watch_t *w = (watch_t *)ctx;
    w->transfers++;
    w->a_low += level(k_cs_a) ? 0u : 1u;
    w->b_low += level(k_cs_b) ? 0u : 1u;
    w->last_timeout_ms = timeout_ms;
    ws_timebase_fake_advance_us(w->cost_us);
}

int main(void)
{
    ws_rcc_fake_reset();
    ws_gpio_fake_reset();
    ws_timebase_fake_reset();
    ws_spi_fake_reset();

    ws_spi_t bus = { 0 };
    ws_spi_io_t io_a = { 0 };
    ws_spi_io_t io_b = { 0 };
    ws_io_spi_device_t a = { .transact = NULL };
    ws_io_spi_device_t b = { .transact = NULL };
    check(WS_FAILED(ws_spi_io_init(&io_a, &bus, k_cs_a, &a)), "uninitialized bus rejected");

    const ws_spi_cfg_t cfg = {
        .instance = WS_SPI_1,
        .max_hz = 5000000u,
        .mode = WS_SPI_MODE_0,
        .sck_pin = { .port = WS_GPIO_PORT_A, .pin = 5u },
        .miso_pin = { .port = WS_GPIO_PORT_A, .pin = 6u },
        .mosi_pin = { .port = WS_GPIO_PORT_A, .pin = 7u },
        .use_miso = true,
        .use_mosi = true,
        .af = 5u,
    };
    check(WS_OK(ws_spi_init(&bus, &cfg)), "bus init");
    check(WS_FAILED(ws_spi_io_init(NULL, &bus, k_cs_a, &a)), "NULL storage rejected");
    check(WS_FAILED(ws_spi_io_init(&io_a, &bus, k_cs_a, NULL)), "NULL output rejected");
    const ws_gpio_t bad_pin = { .port = WS_GPIO_PORT_A, .pin = 16u };
    check(WS_FAILED(ws_spi_io_init(&io_a, &bus, bad_pin, &a)), "bad pin rejected");
    check(a.transact == NULL, "no device after a failed init");

    check(WS_OK(ws_spi_io_init(&io_a, &bus, k_cs_a, &a)), "chip A");
    check(WS_OK(ws_spi_io_init(&io_b, &bus, k_cs_b, &b)), "chip B");
    check(level(k_cs_a) && level(k_cs_b), "both chip selects idle high");
    check(edges(k_cs_a) == 1u, "chip select went straight to high during init");

    /* Command header, then data: one chip-select assertion around both. */
    watch_t w = { .cost_us = 3000u };
    ws_spi_fake_set_on_transfer(WS_SPI_1, on_transfer, &w);
    const uint32_t edges_before = edges(k_cs_a);
    const uint8_t header[2] = { 0x03u, 0x10u };
    const uint8_t scripted[5] = { 0xEEu, 0xEEu, 1u, 2u, 3u };
    uint8_t data[3] = { 0 };
    uint8_t sent[5] = { 0 };
    ws_spi_fake_queue_rx(WS_SPI_1, scripted, sizeof(scripted));
    const ws_io_spi_segment_t read[2] = { { .tx = header, .len = 2u }, { .rx = data, .len = 3u } };
    check(WS_OK(ws_io_spi_transact(&a, read, 2u, 10u)), "two-part read");
    check(data[0] == 1u && data[1] == 2u && data[2] == 3u, "data segment received");
    check(ws_spi_fake_take_tx(WS_SPI_1, sent, 5u) == 5u && sent[0] == 0x03u && sent[1] == 0x10u &&
              sent[2] == 0u,
          "header sent, then zeros");
    check(w.transfers == 2u && w.a_low == 2u && w.b_low == 0u, "only chip A was selected");
    check(w.last_timeout_ms == 7u, "second segment gets the time that is left");
    check(level(k_cs_a), "chip A released");
    check(edges(k_cs_a) - edges_before == 2u, "selected once and released once, no gap between");

    /* The timeout is for the whole transaction. */
    w = (watch_t){ .cost_us = 6000u };
    const ws_io_spi_segment_t three[3] = { { .tx = header, .len = 1u },
                                           { .tx = header, .len = 1u },
                                           { .tx = header, .len = 1u } };
    check(ws_io_spi_transact(&b, three, 3u, 10u).code == WS_IO_TIMEOUT, "overall timeout");
    check(w.transfers == 2u && w.b_low == 2u && w.a_low == 0u, "stopped before the third part");
    check(level(k_cs_b), "chip B released after a timeout");

    /* Every bus failure is reported as itself and always releases chip select. */
    w = (watch_t){ 0 };
    ws_spi_fake_set_busy(WS_SPI_1, true);
    check(ws_io_spi_transfer(&a, NULL, data, 3u, 5u).code == WS_IO_BUSY && level(k_cs_a), "busy");
    ws_spi_fake_set_busy(WS_SPI_1, false);
    ws_spi_fake_set_timeout(WS_SPI_1, true);
    check(ws_io_spi_transfer(&a, NULL, data, 3u, 5u).code == WS_IO_TIMEOUT && level(k_cs_a),
          "timeout");
    ws_spi_fake_set_timeout(WS_SPI_1, false);
    ws_spi_fake_set_bus_error(WS_SPI_1, true);
    check(ws_io_spi_transfer(&a, NULL, data, 3u, 5u).code == WS_IO_BUS_ERROR && level(k_cs_a),
          "bus error");
    ws_spi_fake_set_bus_error(WS_SPI_1, false);
    check(WS_OK(ws_io_spi_transfer(&a, NULL, data, 3u, 5u)), "works again afterwards");

    printf("io_spi_test: %d checks, %d failures: %s\n", s_checks, s_failures,
           s_failures == 0 ? "PASS" : "FAIL");
    return s_failures == 0 ? 0 : 1;
}
