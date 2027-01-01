# ws-hal-stm32f7-embedded-c

STM32F7 per-peripheral HAL base library (`embedded_system_spec.md` §14, `embedded_c_tech_spec.md` §11.1).

Register access lives **only** in `src/*.c` over CMSIS register definitions (`STM32F746xx` default or `STM32F767xx` via `-DWS_HAL_STM32F7_DEVICE=...`, verified against **DS10916 Rev 5**, **RM0385**, **UM1907**, **DS11532**, **RM0410**, and **UM1974**). Every fallible API returns a `WS_ERROR_TYPE` value from `<ws/error/error.h>`.

## Peripherals & API reference

| Header | Target | Summary |
|---|---|---|
| `<ws/hal/stm32f7/rcc.h>` | `src/rcc.c` / `fake/rcc_fake.c` | Full clock-tree setup (HSI direct or HSE/HSI → PLL, Voltage Scale 1, Over-Drive >180 MHz, Flash wait states + ART, APB1/APB2 prescalers, `SystemCoreClock`), GPIO/peripheral clock enables (`TIM2`, `USART1/3/6`, `SPI1/2`), bus clock queries |
| `<ws/hal/stm32f7/gpio.h>` | `src/gpio.c` / `fake/gpio_fake.c` | Includes `rcc.h`; configures `OTYPER`/`OSPEEDR`/`PUPDR`/`AFR` before `MODER` (glitch-free AF switch); `ws_gpio_init/write/read/toggle` |
| `<ws/hal/stm32f7/timebase.h>` | `src/timebase.c` / `fake/timebase_fake.c` | Includes `rcc.h`; 64-bit monotonic µs clock on **32-bit TIM2** (`TIM2_IRQHandler`, zero conflict with FreeRTOS `SysTick_Handler`) with wrap-race-free `ws_time_us()` and delays |
| `<ws/hal/stm32f7/uart.h>` | `src/uart.c`, `src/uart_buffered.c` / `fake/uart_fake.c` | Includes `gpio.h` + `timebase.h`; multi-instance `ws_uart_t` (`WS_UART_1`/`WS_UART_6` APB2, `WS_UART_3` APB1), clock via `rcc.h`, rounded BRR, bounded `ws_time_us()` TX timeouts, typed `WS_UART_NO_DATA` RX; optional interrupt-driven buffered mode (`ws_uart_start_buffered/read/send`) that never waits and counts lost input; only programs that start it link `USART1/3/6_IRQHandler` |
| `<ws/hal/stm32f7/spi.h>` | `src/spi.c` / `fake/spi_fake.c` | Includes `gpio.h` + `timebase.h`; synchronous 8-bit master `WS_SPI_1` (APB2) / `WS_SPI_2` (APB1) with STM32F7 `FRXTH=1` + 8-bit `DR` access and bounded timeouts |
| `<ws/hal/stm32f7/timer.h>` | `src/timer.c` / `fake/timer_fake.c` | Includes `rcc.h`; periodic basic timers `WS_TIMER_6` (`TIM6_DAC_IRQHandler`) / `WS_TIMER_7` (`TIM7_IRQHandler`) with zero-drift PSC/ARR derivation, Cortex-M7 UIF barrier, and default-off init |
| `<ws/hal/stm32f7/io_spi.h>` | `src/io_spi.c` (target and fake) | Adapter for MCU-neutral component drivers. Link `ws-hal-stm32f7-io` and add `ws-io-embedded-c` to your build, in any order |
| `<ws/hal/stm32f7/system.h>` | `src/system.c` / `fake/system_fake.c` | Nestable `ws_irq_save()` / `ws_irq_restore()` (PRIMASK) and `ws_system_reset()` |
| `<ws/hal/stm32f7/iwdg.h>` | `src/iwdg.c` / `fake/iwdg_fake.c` | Independent watchdog, 1..32768 ms nominal; pair with `ws_rcc_take_reset_cause()` at boot |

## Examples

Runnable host-fake examples live under `examples/`: `rcc_clocks.c`, `gpio_blink.c`, `timebase_delay.c`, `uart_hello.c`, `spi_transfer.c`, `timer_periodic.c`, `watchdog.c`.

## Host fake test seams (`WS_HAL_STM32F7_HOST_FAKE`)

- **RCC:** `ws_rcc_fake_reset`, `ws_rcc_fake_port_enabled`, `ws_rcc_fake_port_enable_count`, `ws_rcc_fake_periph_enabled`, `ws_rcc_fake_get_state`
- **GPIO:** `ws_gpio_fake_reset`, `ws_gpio_fake_inject_read`, `ws_gpio_fake_get_pin_state`
- **Timebase:** `ws_timebase_fake_reset`, `ws_timebase_fake_set_us`, `ws_timebase_fake_advance_us`
- **UART:** `ws_uart_fake_reset`, `ws_uart_fake_take_output`, `ws_uart_fake_inject_rx`, `ws_uart_fake_inject_overrun`, `ws_uart_fake_inject_rx_error`, `ws_uart_fake_set_tx_stall`
- **System:** `ws_system_fake_reset`, `ws_system_fake_irq_masked`, `ws_system_fake_irq_save_count`, `ws_system_fake_reset_count`
- **IWDG:** `ws_iwdg_fake_reset`, `ws_iwdg_fake_advance_ms`, `ws_iwdg_fake_get_state`
- **SPI:** `ws_spi_fake_reset`, `ws_spi_fake_set_on_transfer`, `ws_spi_fake_queue_rx`, `ws_spi_fake_take_tx`, `ws_spi_fake_set_busy`, `ws_spi_fake_set_timeout`, `ws_spi_fake_set_bus_error`, `ws_spi_fake_transfer_count`, `ws_spi_fake_actual_hz`

## Build & test (standalone)

```sh
cmake -S . -B build -G Ninja -DWS_ERROR_DIR=/path/to/ws-error-embedded-c \
    -DWS_IO_DIR=/path/to/ws-io-embedded-c   # optional, builds and tests the driver adapters
cmake --build build && ctest --test-dir build --output-on-failure
```

Target cross-check compiles `src/*.c` with `-mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard` whenever `arm-none-eabi-gcc` and CMSIS headers (`CMSIS_INCLUDE_DIRS` or `$WS_ROOT/ws-libs/`) are present.

## Quirks & errata notes

- **FPU precision:** STM32F745/F746 carries a **single-precision** FPU (`-mfpu=fpv5-sp-d16`, DS10916 Rev 5); never compile with `-mfpu=fpv5-d16`.
- **STM32F746G-DISCO HSE:** X2 is an active 25 MHz oscillator driving `PH0/OSC_IN` (UM1907) — set `.hse_hz = 25000000u, .hse_bypass = true`.
- **No SysTick squat:** `timebase.c` owns `TIM2_IRQHandler`, leaving `SysTick_Handler` free for FreeRTOS.
- **USARTv2 has no FIFO on STM32F7:** a polled receiver loses a byte when it is more than one character late (87 µs at 115200 baud). Use the buffered mode for anything but a console. It owns `USART1/3/6_IRQHandler`; a program that defines one of them itself cannot use it.
- **No direct `RCC->` pokes outside `rcc.c`:** `gpio.c`, `timebase.c`, `uart.c`, and `spi.c` enable their clocks strictly through `rcc.h`.
- **IWDG accuracy:** the LSI spans 17..47 kHz, so a 1000 ms setting expires after roughly 0.7..1.9 s.
- **IWDG and debuggers:** OpenOCD freezes the IWDG while the core is halted, so it does not protect outputs during a debug halt.
- **STM32F7 SPI 8-bit FIFO packing:** Unlike STM32F4, STM32F7 SPI carries a 32-bit FIFO with programmable data size (`CR2.DS=7`) and RX threshold (`CR2.FRXTH=1`). `src/spi.c` accesses `SPIx->DR` strictly through `*(volatile uint8_t *)&regs->DR` so each write shifts one byte instead of packing two (RM0385 §33.5.9).

## Licence

MIT, see [LICENSE](LICENSE).
