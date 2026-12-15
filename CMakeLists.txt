cmake_minimum_required(VERSION 3.20)
project(
  Quad-Sim
  VERSION 0.1.0
  LANGUAGES CXX C)

include_directories(${CMAKE_SOURCE_DIR}/inc)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -Wall")
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)
