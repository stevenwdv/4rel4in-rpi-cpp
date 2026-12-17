cmake_minimum_required(VERSION 3.21...3.31.7)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_LINK_LIBRARIES_ONLY_TARGETS ON)

project(4rel4in-rpi-cpp CXX)

add_compile_options(-Wall -Wextra -Wpedantic -Wconversion)

add_library(4rel4in-rpi-cpp
	src/board.cpp include/4rel4in-rpi-cpp/board.hpp
)
target_include_directories(4rel4in-rpi-cpp PRIVATE include/4rel4in-rpi-cpp)
target_include_directories(4rel4in-rpi-cpp INTERFACE include)
# Potentially requires e.g. i2c-tools package
target_link_libraries(4rel4in-rpi-cpp PRIVATE -li2c)
