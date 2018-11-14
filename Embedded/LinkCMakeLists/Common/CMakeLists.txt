include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -D_MICROCONTROLLER")
px4_add_library( lib__Common Common/blank.cpp)

# target_link_libraries(lib__Common PRIVATE platforms__common)
