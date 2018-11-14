include_directories(${CMAKE_SOURCE_DIR}/src/lib/Common/)
include_directories(${CMAKE_SOURCE_DIR}/src/lib/Components/)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -D_MICROCONTROLLER")
px4_add_library( lib__Components
	Components/Logic/QuadcopterLogic.cpp
	Components/Logic/KalmanFilter6DOF.cpp
	#-D_MICROCONTROLLER
				#STACK_MAIN 1500
	#SRCS
	#DEPENDS
	#platforms__common
		#lib__Common
	)

target_link_libraries(lib__Components PRIVATE lib__Common)
