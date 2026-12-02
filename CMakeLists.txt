cmake_minimum_required(VERSION 3.13)

# Default locations: ~/.pico-sdk/sdk and ~/.pico-sdk/pimoroni-pico (sibling).
if(NOT DEFINED PICO_SDK_PATH AND NOT DEFINED ENV{PICO_SDK_PATH})
  set(PICO_SDK_PATH $ENV{HOME}/.pico-sdk/sdk)
endif()
# Pico 2 W by default; -DPICO_BOARD=pico (RP2040) or pico2 for the others.
if(NOT DEFINED PICO_BOARD)
  set(PICO_BOARD pico2_w)
endif()

include(pico_sdk_import.cmake)
include(pimoroni_pico_import.cmake)

project(dice C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

include(common/pimoroni_bus)
include(libraries/pico_graphics/pico_graphics)
include(drivers/st7789/st7789)
include(drivers/rgbled/rgbled)

add_executable(dice main.cpp)
target_compile_options(dice PRIVATE -Wall)
target_link_libraries(dice
  pico_stdlib pico_rand hardware_spi hardware_dma hardware_flash hardware_sync hardware_watchdog
  pico_graphics st7789 rgbled)

# USB serial: debug commands and timings; opening it at 1200 baud enters BOOTSEL.
pico_enable_stdio_usb(dice 1)
pico_enable_stdio_uart(dice 0)
pico_add_extra_outputs(dice)
