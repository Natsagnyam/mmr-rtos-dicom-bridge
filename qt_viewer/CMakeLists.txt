cmake_minimum_required(VERSION 3.21)
project(mmr_qt_viewer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGLWidgets)
qt_standard_project_setup()

qt_add_executable(mmr_qt_viewer
    src/main.cpp
)

target_include_directories(mmr_qt_viewer PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../firmware_bridge)
target_link_libraries(mmr_qt_viewer PRIVATE Qt6::Widgets Qt6::OpenGLWidgets)
