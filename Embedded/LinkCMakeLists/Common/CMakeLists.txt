add_definitions(-D_MICROCONTROLLER)

include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)


px4_add_module(
	MODULE lib__Common
	COMPILE_FLAGS
	SRCS
		Common/test.cpp
	)
