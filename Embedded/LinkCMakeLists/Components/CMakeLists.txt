include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)
include_directories(${CMAKE_SOURCE_DIR}/src/lib/Components/)

px4_add_module(
	MODULE lib__Components
	COMPILE_FLAGS
        -D_MICROCONTROLLER
	STACK_MAIN 1500
	SRCS
		Components/Logic/QuadcopterLogic.cpp
		Components/Logic/GyrocopterLogic.cpp
		Components/Logic/KalmanFilter6DOF.cpp
	DEPENDS
		platforms__common
		lib__Common
	)
