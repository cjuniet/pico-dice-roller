# Host tests (run on the development machine, not the Pico):
#   cmake -S tests -B build-tests -G Ninja && cmake --build build-tests && ctest --test-dir build-tests
cmake_minimum_required(VERSION 3.13)
project(dice_tests CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
enable_testing()

add_executable(test_models test_models.cpp ../models.cpp)
target_compile_options(test_models PRIVATE -Wall -Wextra)
add_test(NAME models COMMAND test_models)

# Label bitmaps: glyph code plus the Hershey font data from pimoroni-pico.
if(NOT PIMORONI_PICO_PATH)
  if(DEFINED ENV{PIMORONI_PICO_PATH})
    set(PIMORONI_PICO_PATH $ENV{PIMORONI_PICO_PATH})
  else()
    set(PIMORONI_PICO_PATH $ENV{HOME}/.pico-sdk/pimoroni-pico)
  endif()
endif()
add_executable(test_labels test_labels.cpp ../glyphs.cpp ../gfx.cpp ../models.cpp
  ${PIMORONI_PICO_PATH}/libraries/hershey_fonts/hershey_fonts_data.cpp)
target_include_directories(test_labels PRIVATE ${PIMORONI_PICO_PATH})
target_compile_options(test_labels PRIVATE -Wall -Wextra)
add_test(NAME labels COMMAND test_labels)

add_executable(test_render test_render.cpp ../render3d.cpp ../glyphs.cpp ../gfx.cpp ../models.cpp
  ${PIMORONI_PICO_PATH}/libraries/hershey_fonts/hershey_fonts_data.cpp)
target_include_directories(test_render PRIVATE ${PIMORONI_PICO_PATH})
target_compile_options(test_render PRIVATE -Wall -Wextra)
add_test(NAME render COMMAND test_render)
