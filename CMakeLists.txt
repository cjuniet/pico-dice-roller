cmake_minimum_required(VERSION 3.13)

# Default locations: ~/.pico-sdk/sdk and ~/.pico-sdk/pimoroni-pico (sibling).
if(NOT DEFINED PICO_SDK_PATH AND NOT DEFINED ENV{PICO_SDK_PATH})
  set(PICO_SDK_PATH $ENV{HOME}/.pico-sdk/sdk)
endif()
# Pico 2 W by default; pico2 and pimoroni_explorer also work. RP2350 only: the original Pico
# (RP2040) is too slow for the 3D dice, use the v1-flat tag for it.
if(NOT DEFINED PICO_BOARD)
  set(PICO_BOARD pico2_w)
endif()

include(pico_sdk_import.cmake)
include(pimoroni_pico_import.cmake)

project(dice C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

pico_sdk_init()

if(PICO_PLATFORM MATCHES "rp2040")
  message(FATAL_ERROR "The 3D dice need an RP2350 board (Pico 2). For the original Pico, build the v1-flat tag.")
endif()

include(common/pimoroni_bus)
include(libraries/pico_graphics/pico_graphics)
include(drivers/st7789/st7789)
include(drivers/rgbled/rgbled)

add_executable(dice main.cpp gfx.cpp glyphs.cpp models.cpp render3d.cpp)
target_compile_options(dice PRIVATE -Wall)
target_link_libraries(dice
  pico_stdlib pico_rand pico_multicore pico_flash hardware_spi hardware_dma hardware_flash hardware_sync
  hardware_watchdog pico_graphics st7789 rgbled)
# Pimoroni Explorer (-DPICO_BOARD=pimoroni_explorer): 320x240 parallel display, six buttons.
if(PICO_BOARD STREQUAL "pimoroni_explorer")
  target_compile_definitions(dice PRIVATE DICE_EXPLORER=1)
  target_link_libraries(dice hardware_pio hardware_pwm)
endif()

# USB serial: debug commands and timings; opening it at 1200 baud enters BOOTSEL.
pico_enable_stdio_usb(dice 1)
pico_enable_stdio_uart(dice 0)
pico_add_extra_outputs(dice)

# Keep the firmware below the settings sector (SETTINGS_OFFSET, 256 KB).
add_custom_command(TARGET dice POST_BUILD
  COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:dice> -DLIMIT=262144
          -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_size.cmake)
