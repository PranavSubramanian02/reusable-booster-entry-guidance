cmake_minimum_required(VERSION 3.20)
project(ethrealx_entry_gnc VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_library(ethrealx_gnc INTERFACE)
target_include_directories(ethrealx_gnc INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/cpp/include)
target_compile_options(ethrealx_gnc INTERFACE -Wall -Wextra -Wpedantic)

find_package(Threads REQUIRED)

add_executable(gnc_sim cpp/src/main.cpp)
target_link_libraries(gnc_sim PRIVATE ethrealx_gnc Threads::Threads)
target_compile_options(gnc_sim PRIVATE -O3)

add_executable(test_gnc_core cpp/tests/test_gnc_core.cpp)
target_link_libraries(test_gnc_core PRIVATE ethrealx_gnc)
target_compile_options(test_gnc_core PRIVATE -O2)

enable_testing()
add_test(NAME gnc_core_tests COMMAND test_gnc_core)
