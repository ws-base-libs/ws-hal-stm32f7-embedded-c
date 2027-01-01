cmake_minimum_required(VERSION 3.21)

# ws-hal-stm32f7-embedded-c — STM32F7 HAL base library (rcc, gpio, timebase, uart, spi, timer, system, iwdg).
project(ws-hal-stm32f7-embedded-c
    VERSION 0.7.0
    DESCRIPTION "ws HAL base library for STM32F7: rcc + gpio + timebase + uart + spi + timer + system + iwdg"
    LANGUAGES C)

set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(WS_HAL_WARNING_FLAGS -Wall -Wextra -Werror)
else()
    set(WS_HAL_WARNING_FLAGS "")
endif()

if(CMAKE_CROSSCOMPILING)
    set(_ws_hal_fake_default OFF)
else()
    set(_ws_hal_fake_default ON)
endif()

option(WS_HAL_STM32F7_USE_FAKE
    "Build the host fake implementation instead of the CMSIS register implementation"
    ${_ws_hal_fake_default})

set(CMSIS_INCLUDE_DIRS "" CACHE STRING
    "Semicolon-separated CMSIS include dirs (cmsis_device_f7/Include;CMSIS_6/CMSIS/Core/Include)")

set(WS_HAL_STM32F7_DEVICE "STM32F746xx" CACHE STRING
    "Target STM32F7 CMSIS device macro (STM32F746xx or STM32F767xx)")
set_property(CACHE WS_HAL_STM32F7_DEVICE PROPERTY STRINGS STM32F746xx STM32F767xx)
if(NOT WS_HAL_STM32F7_DEVICE STREQUAL "STM32F746xx" AND NOT WS_HAL_STM32F7_DEVICE STREQUAL "STM32F767xx")
    message(FATAL_ERROR
        "ws-hal-stm32f7-embedded-c: unsupported WS_HAL_STM32F7_DEVICE='${WS_HAL_STM32F7_DEVICE}' "
        "(expected STM32F746xx or STM32F767xx).")
endif()

# Resolve ws-error-embedded-c without reaching into a parent project tree.
if(NOT TARGET ws-error-embedded-c)
    set(WS_ERROR_DIR "" CACHE PATH "Path to ws-error-embedded-c checkout (or resolved from $WS_ROOT/ws-libs)")
    set(_ws_err_src "${WS_ERROR_DIR}")
    if(NOT _ws_err_src AND DEFINED ENV{WS_ROOT} AND EXISTS "$ENV{WS_ROOT}/ws-libs/ws-error-embedded-c/CMakeLists.txt")
        set(_ws_err_src "$ENV{WS_ROOT}/ws-libs/ws-error-embedded-c")
    endif()
    if(_ws_err_src AND EXISTS "${_ws_err_src}/CMakeLists.txt")
        add_subdirectory("${_ws_err_src}" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ws-error-embedded-c")
    else()
        find_package(ws-error-embedded-c REQUIRED)
    endif()
endif()

# Resolve CMSIS headers from CMSIS_INCLUDE_DIRS or $WS_ROOT/ws-libs/ (never ../../../).
set(_ws_cmsis_dirs ${CMSIS_INCLUDE_DIRS})
if(NOT _ws_cmsis_dirs AND DEFINED ENV{WS_ROOT})
    foreach(_probe
            "$ENV{WS_ROOT}/ws-libs/cmsis_device_f7/Include"
            "$ENV{WS_ROOT}/ws-libs/CMSIS_6/CMSIS/Core/Include")
        if(IS_DIRECTORY "${_probe}")
            list(APPEND _ws_cmsis_dirs "${_probe}")
        endif()
    endforeach()
endif()

set(_ws_cmsis_valid FALSE)
set(_ws_cmsis_missing "")
if(_ws_cmsis_dirs)
    set(_ws_cmsis_valid TRUE)
    foreach(_dir IN LISTS _ws_cmsis_dirs)
        if(NOT IS_DIRECTORY "${_dir}")
            set(_ws_cmsis_valid FALSE)
            list(APPEND _ws_cmsis_missing "${_dir}")
        endif()
    endforeach()
endif()

if(WS_HAL_STM32F7_USE_FAKE)
    add_library(ws-hal-stm32f7-embedded-c STATIC
        fake/rcc_fake.c
        fake/gpio_fake.c
        fake/timebase_fake.c
        fake/uart_fake.c
        fake/spi_fake.c
        fake/timer_fake.c
        fake/system_fake.c
        fake/iwdg_fake.c)
    target_compile_definitions(ws-hal-stm32f7-embedded-c PUBLIC WS_HAL_STM32F7_HOST_FAKE)
else()
    if(NOT _ws_cmsis_valid)
        message(FATAL_ERROR
            "ws-hal-stm32f7-embedded-c: WS_HAL_STM32F7_USE_FAKE=OFF requires existing CMSIS include "
            "directories via -DCMSIS_INCLUDE_DIRS=... or synced $WS_ROOT/ws-libs/{cmsis_device_f7,CMSIS_6}. "
            "Missing: '${_ws_cmsis_missing}' (configured: '${_ws_cmsis_dirs}').")
    endif()
    add_library(ws-hal-stm32f7-embedded-c STATIC
        src/rcc.c
        src/gpio.c
        src/timebase.c
        src/uart.c
        src/uart_buffered.c
        src/spi.c
        src/timer.c
        src/system.c
        src/iwdg.c)
    target_compile_definitions(ws-hal-stm32f7-embedded-c PRIVATE ${WS_HAL_STM32F7_DEVICE})
    target_include_directories(ws-hal-stm32f7-embedded-c PRIVATE ${_ws_cmsis_dirs})
endif()

add_library(ws-hal::ws-hal-stm32f7-embedded-c ALIAS ws-hal-stm32f7-embedded-c)
target_link_libraries(ws-hal-stm32f7-embedded-c PUBLIC ws-error-embedded-c)
target_include_directories(ws-hal-stm32f7-embedded-c
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
target_compile_options(ws-hal-stm32f7-embedded-c PRIVATE ${WS_HAL_WARNING_FLAGS})

# Optional: adapters that let MCU-neutral component drivers use this HAL. The target always exists
# but is only built when something links it, so the parent project may add ws-io-embedded-c before
# or after this library, or not at all. WS_IO_DIR is for standalone builds.
set(WS_IO_DIR "" CACHE PATH "Path to a ws-io-embedded-c checkout (optional, standalone builds)")
if(NOT TARGET ws-io-embedded-c AND EXISTS "${WS_IO_DIR}/CMakeLists.txt")
    add_subdirectory("${WS_IO_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/_deps/ws-io-embedded-c")
endif()
add_library(ws-hal-stm32f7-io STATIC EXCLUDE_FROM_ALL src/io_spi.c)
target_link_libraries(ws-hal-stm32f7-io PUBLIC ws-hal-stm32f7-embedded-c ws-io-embedded-c)
target_compile_options(ws-hal-stm32f7-io PRIVATE ${WS_HAL_WARNING_FLAGS})

if(CMAKE_PROJECT_NAME STREQUAL PROJECT_NAME AND WS_HAL_STM32F7_USE_FAKE)
    include(CTest)
    if(BUILD_TESTING)
        foreach(_unit rcc gpio timebase uart spi timer system iwdg)
            add_executable(${_unit}_test tests/${_unit}_test.c)
            target_link_libraries(${_unit}_test PRIVATE ws-hal-stm32f7-embedded-c)
            target_compile_options(${_unit}_test PRIVATE ${WS_HAL_WARNING_FLAGS})
            add_test(NAME ${_unit}_test COMMAND ${_unit}_test)
            set_tests_properties(${_unit}_test PROPERTIES TIMEOUT 10)
        endforeach()
        if(TARGET ws-io-embedded-c)
            add_executable(io_spi_test tests/io_spi_test.c)
            target_link_libraries(io_spi_test PRIVATE ws-hal-stm32f7-io)
            target_compile_options(io_spi_test PRIVATE ${WS_HAL_WARNING_FLAGS})
            add_test(NAME io_spi_test COMMAND io_spi_test)
            set_tests_properties(io_spi_test PROPERTIES TIMEOUT 10)
        endif()
        foreach(_ex rcc_clocks gpio_blink timebase_delay uart_hello spi_transfer timer_periodic watchdog)
            add_executable(${_ex}_example examples/${_ex}.c)
            target_link_libraries(${_ex}_example PRIVATE ws-hal-stm32f7-embedded-c)
            target_compile_options(${_ex}_example PRIVATE ${WS_HAL_WARNING_FLAGS})
        endforeach()
    endif()

    # Optional target cross-check (single-precision FPv5-SP-D16 per DS10916 Rev 5).
    find_program(WS_ARM_NONE_EABI_GCC NAMES arm-none-eabi-gcc)
    if(WS_ARM_NONE_EABI_GCC AND _ws_cmsis_valid)
        set(_ws_cross_out "${CMAKE_CURRENT_BINARY_DIR}/cross-check")
        set(_ws_cross_incs)
        foreach(_dir IN LISTS _ws_cmsis_dirs)
            list(APPEND _ws_cross_incs "-I${_dir}")
        endforeach()
        get_target_property(_ws_err_incs ws-error-embedded-c INTERFACE_INCLUDE_DIRECTORIES)
        foreach(_dir IN LISTS _ws_err_incs)
            if(NOT _dir MATCHES "^\\$<INSTALL_INTERFACE:")
                string(REGEX REPLACE "^\\$<BUILD_INTERFACE:(.*)>$" "\\1" _clean_dir "${_dir}")
                list(APPEND _ws_cross_incs "-I${_clean_dir}")
            endif()
        endforeach()

        set(_ws_cross_srcs rcc gpio timebase uart uart_buffered spi timer system iwdg)
        if(TARGET ws-io-embedded-c)
            list(APPEND _ws_cross_srcs io_spi)
            get_target_property(_ws_io_incs ws-io-embedded-c INTERFACE_INCLUDE_DIRECTORIES)
            foreach(_dir IN LISTS _ws_io_incs)
                list(APPEND _ws_cross_incs "-I${_dir}")
            endforeach()
        endif()

        set(_ws_cross_objs)
        foreach(_dev STM32F746xx STM32F767xx)
            foreach(_src IN LISTS _ws_cross_srcs)
                set(_obj "${_ws_cross_out}/${_dev}/${_src}.o")
                add_custom_command(
                    OUTPUT "${_obj}"
                    COMMAND ${CMAKE_COMMAND} -E make_directory "${_ws_cross_out}/${_dev}"
                    COMMAND ${WS_ARM_NONE_EABI_GCC}
                        -mcpu=cortex-m7 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard
                        -std=c17 -Wall -Wextra -Werror "-D${_dev}"
                        ${_ws_cross_incs}
                        "-I${CMAKE_CURRENT_SOURCE_DIR}/include"
                        -c "${CMAKE_CURRENT_SOURCE_DIR}/src/${_src}.c"
                        -o "${_obj}"
                    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/src/${_src}.c"
                            "${CMAKE_CURRENT_SOURCE_DIR}/src/uart_ring.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/src/uart_internal.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/rcc.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/gpio.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/timebase.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/uart.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/spi.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/timer.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/system.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/iwdg.h"
                            "${CMAKE_CURRENT_SOURCE_DIR}/include/ws/hal/stm32f7/io_spi.h"
                    COMMENT "ws-hal-stm32f7 cross-check (${_dev}): src/${_src}.c (Cortex-M7 fpv5-sp-d16)"
                    VERBATIM)
                list(APPEND _ws_cross_objs "${_obj}")
            endforeach()
        endforeach()
        add_custom_target(ws-hal-stm32f7-cross-check ALL DEPENDS ${_ws_cross_objs})
    endif()
endif()
