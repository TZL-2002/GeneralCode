cmake_minimum_required(VERSION 3.5)

project(GeneralCode CXX)

set(BASE_DIR ${CMAKE_CURRENT_LIST_DIR}) 

add_compile_options(-std=c++11)

#find_package(Eigen3 REQUIRED)
#include_directories(EIGEN3_INCLUDE_DIR)
find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})

#Specify Include Directory
set(COMMON_DIR ${BASE_DIR}/Common)
set(COMPONENTS_DIR ${BASE_DIR}/Components)
#set(DEPENDENCIES_INCLUDE_DIR ${BASE_DIR}/Dependencies/include)
#set(DEPENDENCIES_LIB_DIR ${BASE_DIR}/Dependencies/lib)

# Specify Libraries
SET(COMMON_LIBRARY 
	optimized ${BASE_DIR}/lib/Common.lib 
	debug ${BASE_DIR}/lib/CommonD.lib
)
SET(COMPONENTS_LIBRARY 
	optimized ${BASE_DIR}/lib/Components.lib 
	debug ${BASE_DIR}/lib/ComponentsD.lib
)

#set the default path for built executables to the "bin" directory
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_DEBUG ${BASE_DIR}/bin)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY_RELEASE ${BASE_DIR}/bin)
#set the default path for built libraries to the "lib" directory
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_DEBUG ${BASE_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY_RELEASE ${BASE_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_DEBUG ${BASE_DIR}/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY_RELEASE ${BASE_DIR}/lib)  

add_subdirectory(Components)
add_subdirectory(Common)
