file(GLOB_RECURSE COMPONENTS_SOURCE 
	"*.h" 
	"*.hpp"
	"*.cpp"
)

add_library(${PROJECT_NAME} ${COMPONENTS_SOURCE})
set_target_properties( ${PROJECT_NAME} PROPERTIES OUTPUT_NAME_DEBUG ${PROJECT_NAME}D )
set_target_properties( ${PROJECT_NAME} PROPERTIES OUTPUT_NAME_RELEASE ${PROJECT_NAME})

add_dependencies(${PROJECT_NAME} Common)
