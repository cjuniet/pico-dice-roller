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
