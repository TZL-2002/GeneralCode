cmake_minimum_required(VERSION 3.5)

project(GeneralCode CXX)

set(CMAKE_CXX_STANDARD 11) 
set(CMAKE_VERBOSE_MAKEFILE ON)

set(CMAKE_CXX_FLAGS "-g -Wall")

#add_definitions("-j4") #multi-core build, TODO: should be a nicer way to achieve this.

find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

set(ROOT_DIR ${CMAKE_CURRENT_LIST_DIR})
set(COMMON_DIR ${CMAKE_CURRENT_LIST_DIR}/Common)
set(COMPONENTS_DIR ${CMAKE_CURRENT_LIST_DIR}/Components)

add_subdirectory(Common)
add_subdirectory(Components)

add_subdirectory(PC-Apps)
