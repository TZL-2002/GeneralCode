include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)

px4_add_module(
	MODULE lib__Common
	COMPILE_FLAGS
        -D_MICROCONTROLLER
	SRCS
		Common/blank.cpp
	DEPENDS
		platforms__common
	)
