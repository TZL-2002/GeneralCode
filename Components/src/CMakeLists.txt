include_directories(	
	${COMMON_DIR}/include
	${LIB_DIR}/include
)

file(GLOB_RECURSE LIB_SOURCES
	"./*.cpp"
)

set(LIBRARY_NAME Components)

add_library(${LIBRARY_NAME} SHARED ${LIB_SOURCES})

set_target_properties( ${LIBRARY_NAME} PROPERTIES OUTPUT_NAME_DEBUG ${LIBRARY_NAME}D )
set_target_properties( ${LIBRARY_NAME} PROPERTIES OUTPUT_NAME_RELEASE ${LIBRARY_NAME})



