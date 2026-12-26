/**
 * @file io_spi.c
 * @brief ws-hal-stm32f7 IO SPI — adapter over the public SPI and GPIO API.
 *
 * Touches no registers, so the same file is used on target and with the host fakes.
 */
#include <stddef.h>

#include <ws/hal/stm32f7/io_spi.h>
#include <ws/hal/stm32f7/timebase.h>

static ws_io_err_t s_map_error(ws_spi_err_t code)
{
    switch (code) {
    case WS_SPI_OK:
        return WS_IO_OK;
    case WS_SPI_BUSY:
        return WS_IO_BUSY;
    case WS_SPI_TIMEOUT:
        return WS_IO_TIMEOUT;
    case WS_SPI_BUS_ERROR:
        return WS_IO_BUS_ERROR;
    case WS_SPI_BAD_CONFIG:
    default:
        return WS_IO_BAD_CONFIG;
    }
}

static ws_io_error_t s_transact(void *ctx, const ws_io_spi_segment_t *segments, size_t count,
                                uint32_t timeout_ms)
{
    ws_spi_io_t *io = (ws_spi_io_t *)ctx;
    const uint64_t start_us = ws_time_us();

    if (WS_FAILED(ws_gpio_write(&io->cs, false))) {
        return WS_ERR(ws_io_error_t, WS_IO_BAD_CONFIG, WS_SEVERITY_DEGRADED,
                      "SPI chip select failed", "ws_spi_io.transact");
    }

    /* The timeout covers the whole transaction, so each segment gets what is left of it. */
    ws_io_err_t code = WS_IO_OK;
    for (size_t i = 0u; i < count && code == WS_IO_OK; ++i) {
        const uint64_t elapsed_ms = (ws_time_us() - start_us) / 1000ULL;
        if (elapsed_ms >= (uint64_t)timeout_ms) {
            code = WS_IO_TIMEOUT;
            break;
        }
        code = s_map_error(ws_spi_transfer(io->bus, segments[i].tx, segments[i].rx, segments[i].len,
                                           timeout_ms - (uint32_t)elapsed_ms)
                               .code);
    }

    (void)ws_gpio_write(&io->cs, true);
    if (code != WS_IO_OK) {
        return WS_ERR(ws_io_error_t, code, WS_SEVERITY_DEGRADED, "SPI transaction failed",
                      "ws_spi_io.transact");
    }
    return WS_ERR_OK(ws_io_error_t);
}

ws_spi_error_t ws_spi_io_init(ws_spi_io_t *io, ws_spi_t *bus, ws_gpio_t cs, ws_io_spi_device_t *out)
{
    if (io == NULL || bus == NULL || !bus->initialized || out == NULL) {
        return WS_ERR(ws_spi_error_t, WS_SPI_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "NULL argument or uninitialized SPI bus", "ws_spi_io.init");
    }

    const ws_gpio_cfg_t cs_cfg = {
        .mode = WS_GPIO_MODE_OUTPUT_PP,
        .pull = WS_GPIO_PULL_NONE,
        .speed = WS_GPIO_SPEED_HIGH,
        .af = 0u,
    };
    /* Set the output HIGH before the pin becomes an output, so the chip never sees a glitch. */
    if (WS_FAILED(ws_rcc_enable_gpio_port(cs.port)) || WS_FAILED(ws_gpio_write(&cs, true)) ||
        WS_FAILED(ws_gpio_init(&cs, &cs_cfg))) {
        return WS_ERR(ws_spi_error_t, WS_SPI_BAD_CONFIG, WS_SEVERITY_RECOVERABLE,
                      "SPI chip-select pin config failed", "ws_spi_io.init");
    }

    io->bus = bus;
    io->cs = cs;
    *out = (ws_io_spi_device_t){ .transact = s_transact, .ctx = io };
    return WS_ERR_OK(ws_spi_error_t);
}
