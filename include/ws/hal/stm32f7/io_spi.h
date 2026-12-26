/**
 * @file io_spi.h
 * @brief ws-hal-stm32f7 IO SPI — lets MCU-neutral component drivers use an STM32F7 SPI bus.
 *
 * Turns one initialized ws_spi_t plus one chip-select pin into the ws_io_spi_device_t that
 * drivers expect. Several chips can share a bus: give each its own ws_spi_io_t and pin. They
 * share the bus settings too, so pick a speed and SPI mode every chip on it accepts.
 *
 * Link the separate target ws-hal-stm32f7-io to use it. It is only built when linked, and only
 * then needs ws-io-embedded-c, so other projects have no extra dependency.
 *
 * Not reentrant: all chips on one bus must be used from a single task, or behind a lock.
 */
#ifndef WS_WS_HAL_STM32F7_IO_SPI_H
#define WS_WS_HAL_STM32F7_IO_SPI_H

#include <ws/hal/stm32f7/gpio.h>
#include <ws/hal/stm32f7/spi.h>
#include <ws/io/spi.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief State behind one chip. Must outlive the device made from it; treat as private. */
typedef struct {
    ws_spi_t *bus;
    ws_gpio_t cs;
} ws_spi_io_t;

/**
 * @brief Configure @p cs as an idle-high output and describe the chip in @p out.
 *
 * @param io   storage for this chip.
 * @param bus  already initialized with ws_spi_init(); the timebase must be running.
 * @param cs   active-low chip-select pin.
 * @param out  device to hand to a component driver.
 */
ws_spi_error_t ws_spi_io_init(ws_spi_io_t *io, ws_spi_t *bus, ws_gpio_t cs,
                              ws_io_spi_device_t *out);

#ifdef __cplusplus
}
#endif

#endif /* WS_WS_HAL_STM32F7_IO_SPI_H */
