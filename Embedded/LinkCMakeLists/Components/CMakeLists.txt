add_definitions(-D_MICROCONTROLLER)

include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)
include_directories(${CMAKE_SOURCE_DIR}/src/lib/Components/)

px4_add_module(
	MODULE lib__Components
	STACK_MAIN 1500
	COMPILE_FLAGS
	SRCS
		Components/Logic/QuadcopterLogic.cpp
		Components/Logic/KalmanFilter6DOF.cpp
	DEPENDS
		lib__Common
	)
