file(GLOB_RECURSE COMMON_SOURCE 
	"*.h" 
	"*.hpp"
	"*.cpp"
)

add_library(${PROJECT_NAME} ${COMMON_SOURCE})
set_target_properties( ${PROJECT_NAME} PROPERTIES OUTPUT_NAME_DEBUG ${PROJECT_NAME}D )
set_target_properties( ${PROJECT_NAME} PROPERTIES OUTPUT_NAME_RELEASE ${PROJECT_NAME})
