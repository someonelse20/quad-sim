cmake_minimum_required(VERSION 3.20)
project(
  Quad-Sim
  VERSION 0.1.0
  LANGUAGES CXX C)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -Wall")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -O3 -Wall")
set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

find_package(Eigen3 REQUIRED NO_MODULE)

include_directories(${CMAKE_SOURCE_DIR}/inc)
include_directories(${CMAKE_SOURCE_DIR}/flightController/inc)

add_library(sim STATIC ${CMAKE_SOURCE_DIR}/src/quad.cpp)
target_link_libraries(sim PRIVATE Eigen3::Eigen)

add_library(
  flightController STATIC
  ${CMAKE_SOURCE_DIR}/flightController/src/flightController.cpp
  ${CMAKE_SOURCE_DIR}/flightController/src/pid.cpp)
target_link_libraries(flightController PRIVATE Eigen3::Eigen)

add_executable(quad-sim ${CMAKE_SOURCE_DIR}/src/main.cpp)
target_link_libraries(quad-sim PRIVATE sim flightController Eigen3::Eigen)
