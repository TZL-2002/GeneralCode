include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)
include_directories(${CMAKE_SOURCE_DIR}/src/lib/Components/)

px4_add_module(
	MODULE Apps__raw_radio
	COMPILE_FLAGS
        -D_MICROCONTROLLER
	MAIN raw_radio
	STACK_MAIN 2000
	SRCS
		raw_radio.c
	DEPENDS
		platforms__common
		lib__Common
		lib__Components
	)
# vim: set noet ft=cmake fenc=utf-8 ff=unix : 
