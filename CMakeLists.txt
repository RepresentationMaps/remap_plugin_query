cmake_minimum_required(VERSION 3.8...3.14)
project(remap_plugin_query)

add_compile_options(-fPIC)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# Targets
ament_auto_add_library(${PROJECT_NAME} SHARED
src/remap_plugin_query/plugin_query.cpp)

# yaml-cpp >= 0.8 only exports a CMake target, which ament_auto does not
# link: without it the plugin fails to dlopen (undefined YAML symbols) and
# takes remap_manager down when loaded.
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(${PROJECT_NAME} yaml-cpp::yaml-cpp)
else()
  target_link_libraries(${PROJECT_NAME} yaml-cpp)
endif()

pluginlib_export_plugin_description_file(remap_plugin_base plugins.xml)

# Testing
if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()
endif()

# ament_index_register_resource("remap.plugin_configuration" CONTENT queries/kitchen_query.yml)
set(TARGET_DIRECTORY ${PROJECT_SOURCE_DIR}/queries)

file(GLOB QUERIES ${TARGET_DIRECTORY}/*)

file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/queries_tmp "")

foreach(QUERY_PATH ${QUERIES})
  file(SIZE ${CMAKE_CURRENT_BINARY_DIR}/queries_tmp FILE_SIZE)
  if(FILE_SIZE GREATER 0)
    file(APPEND ${CMAKE_CURRENT_BINARY_DIR}/queries_tmp ";")
  endif()
  string(REGEX REPLACE ".*/([^/]+/[^/]+)$" "\\1" QUERY_PATH_RELATIVE "${QUERY_PATH}")
  file(APPEND ${CMAKE_CURRENT_BINARY_DIR}/queries_tmp ${QUERY_PATH_RELATIVE})
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/queries_tmp
    DESTINATION share/ament_index/resource_index/remap.plugin_configuration/ RENAME ${PROJECT_NAME})
endforeach()
ament_index_register_resource("pal_configuration.remap_manager" CONTENT config/00-query.yml)

ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR INSTALL_TO_SHARE config queries)
