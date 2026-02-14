cmake_minimum_required(VERSION 3.10)
project(RL-Simulator CXX)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(APPLICATION_NAME RL-Simulator)

# Add pybind11 path to CMAKE_PREFIX_PATH
#set(CMAKE_PREFIX_PATH "/home/rich/miniconda3/envs/tiltrotor/lib/python3.10/site-packages/pybind11/share/cmake/pybind11" ${CMAKE_PREFIX_PATH})
set(CMAKE_PREFIX_PATH "/home/ziling/anaconda3/envs/cp160/lib/python3.10/site-packages/pybind11/share/cmake/pybind11" ${CMAKE_PREFIX_PATH})

# Find Eigen3 and pybind11
find_package(Eigen3 REQUIRED)
find_package(pybind11 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIR})
include_directories(${pybind11_INCLUDE_DIRS})

# Include Common and Components directories
include_directories(${CMAKE_SOURCE_DIR}/../../Common)
include_directories(${CMAKE_SOURCE_DIR}/../../Components)

# Source files
file(GLOB_RECURSE PROJECT_SOURCE "*.cpp")

set(SOURCE_FILES main.cpp QuadSimEnv.cpp)
# set(SOURCE_FILES main.cpp TiltrotorCtrlTest.cpp)

# Add executable
add_executable(${APPLICATION_NAME} ${SOURCE_FILES})

# Add pybind11 module
add_library(pybind_wrapper MODULE ${PROJECT_SOURCE} pybind_wrapper.cpp)
set_target_properties(pybind_wrapper PROPERTIES PREFIX "")

# add_library(tiltrotor_ctrl_test MODULE ${PROJECT_SOURCE} tiltrotor_ctrl_test.cpp)
# set_target_properties(tiltrotor_ctrl_test PROPERTIES PREFIX "")

# Link libraries to executable
target_link_libraries(${APPLICATION_NAME}
    Common
    Components
)

# Link libraries to pybind11 module
# target_link_libraries(tiltrotor_ctrl_test PRIVATE
target_link_libraries(pybind_wrapper PRIVATE
    pybind11::module
    Common
    Components
)

# Link Python libraries
find_package(Python3 REQUIRED COMPONENTS Development)
#arget_link_libraries(pybind_wrapper PRIVATE Python3::Python)
# target_link_libraries(tiltrotor_ctrl_test PRIVATE Python3::Python)

# Install pybind_wrapper to build directory
install(TARGETS pybind_wrapper DESTINATION ${CMAKE_BINARY_DIR})
# install(TARGETS tiltrotor_ctrl_test DESTINATION ${CMAKE_BINARY_DIR})