add_definitions(-D_MICROCONTROLLER)

include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)
include_directories(${CMAKE_SOURCE_DIR}/src/lib/Components/)

px4_add_module(
	MODULE lib__Components
	COMPILE_FLAGS
	SRCS
		Components/Logic/QuadcopterLogic.cpp
	DEPENDS
		lib__Common
	)
