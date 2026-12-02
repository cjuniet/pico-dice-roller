# Fails the build if the firmware reaches the settings sector (see SETTINGS_OFFSET
# in main.cpp): saving would otherwise be refused at run time, silently.
# Usage: cmake -DNM=<nm> -DELF=<file> -DLIMIT=<bytes> -P check_size.cmake
execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE symbols RESULT_VARIABLE result)
if(NOT result EQUAL 0)
  message(FATAL_ERROR "check_size: ${NM} failed on ${ELF}")
endif()
string(REGEX MATCH "([0-9a-fA-F]+) [A-Za-z] __flash_binary_end" _ "${symbols}")
if(NOT CMAKE_MATCH_1)
  message(FATAL_ERROR "check_size: __flash_binary_end not found in ${ELF}")
endif()
math(EXPR used "0x${CMAKE_MATCH_1} - 0x10000000")
if(used GREATER LIMIT)
  message(FATAL_ERROR "Firmware is ${used} bytes, past the settings sector at ${LIMIT}: move SETTINGS_OFFSET.")
endif()
message(STATUS "Firmware size ${used} of ${LIMIT} bytes before the settings sector")
