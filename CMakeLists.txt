cmake_minimum_required(VERSION 3.20)
project(
  Quad-Sim
  VERSION 0.1.0
  LANGUAGES CXX C)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -Wall")
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

include_directories(${CMAKE_SOURCE_DIR}/inc)

add_library(sim STATIC ${CMAKE_SOURCE_DIR}/src/quad.cpp)

add_executable(quad-sim ${CMAKE_SOURCE_DIR}/src/main.cpp)
target_link_libraries(quad-sim PRIVATE sim)
