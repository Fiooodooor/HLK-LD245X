cmake_minimum_required(VERSION 3.16)
project(hlk_radar LANGUAGES CXX)

set(src ${CMAKE_CURRENT_SOURCE_DIR}/../../src)
add_executable(radar main.cpp ${src}/LD245X.cpp ${src}/RadarTarget.cpp
               ${src}/LD2450.cpp ${src}/LD2451.cpp ${src}/LD2420.cpp)
target_compile_features(radar PRIVATE cxx_std_17)
target_compile_options(radar PRIVATE -Wall -Wextra -Werror)
target_include_directories(radar PRIVATE compat ${src})
target_compile_definitions(radar PRIVATE ARDUINO=100 FORCE_HARDWARE_SERIAL DEBUG_DISABLE_ALL)

include(CTest)
if(BUILD_TESTING)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME serial_reports COMMAND ${Python3_EXECUTABLE}
           ${CMAKE_CURRENT_SOURCE_DIR}/test_serial.py $<TARGET_FILE:radar>)
  set_tests_properties(serial_reports PROPERTIES TIMEOUT 30)
endif()
