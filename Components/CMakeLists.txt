project(Components CXX)

include_directories( 	
	${EIGEN3_INCLUDE_DIR}
	${COMMON_DIR}
	${COMPONENTS_DIR} 
)

add_subdirectory(Components)

