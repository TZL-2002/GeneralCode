add_definitions(-D_MICROCONTROLLER)

include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)
include_directories(${CMAKE_SOURCE_DIR}/src/lib/Components/)

add_definitions(-D_MICROCONTROLLER)

px4_add_module(
	MODULE Apps__QuadcopterLogic
	COMPILE_FLAGS
	MAIN QuadcopterLogic
	SRCS
		main.cpp
	)
# vim: set noet ft=cmake fenc=utf-8 ff=unix :
