cmake_minimum_required(VERSION 3.21)
project(mmr_unit_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(GTest REQUIRED)
enable_testing()

add_executable(mmr_tests
    test_core.cpp
    test_cobs_and_loopback.cpp
)
target_include_directories(mmr_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../firmware_bridge)
target_link_libraries(mmr_tests PRIVATE GTest::gtest_main)

include(GoogleTest)
gtest_discover_tests(mmr_tests)
