project(Apps CXX)

#Common includes for all Apps:
include_directories(	
	${COMMON_DIR}/include
	${COMPONENTS_DIR}/include
)

add_subdirectory(TestApp)
add_subdirectory(Simulator)