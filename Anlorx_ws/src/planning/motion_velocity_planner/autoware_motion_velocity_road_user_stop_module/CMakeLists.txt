cmake_minimum_required(VERSION 3.14)
project(autoware_motion_velocity_road_user_stop_module)

find_package(autoware_cmake REQUIRED)

# ================= Fix TinyXML2 =================

set(TINYXML2_LIBRARY
  "/usr/lib/x86_64-linux-gnu/libtinyxml2.so"
)

set(TINYXML2_INCLUDE_DIR "/usr/include")

if(NOT TARGET tinyxml2::tinyxml2)
  add_library(tinyxml2::tinyxml2 UNKNOWN IMPORTED GLOBAL)

  set_target_properties(tinyxml2::tinyxml2 PROPERTIES
    IMPORTED_LOCATION "${TINYXML2_LIBRARY}"
    INTERFACE_INCLUDE_DIRECTORIES "${TINYXML2_INCLUDE_DIR}"
  )
endif()

set(TinyXML2_FOUND TRUE)
set(TinyXML2_LIBRARIES tinyxml2::tinyxml2)
set(TinyXML2_INCLUDE_DIRS "${TINYXML2_INCLUDE_DIR}")
set(TinyXML2_TARGETS tinyxml2::tinyxml2)

# ================================================

autoware_package()

# Generate parameter library
generate_parameter_library(road_user_stop_module_parameters
  param/road_user_stop_module_parameters.yaml
)

pluginlib_export_plugin_description_file(autoware_motion_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

# Link parameter library
target_link_libraries(${PROJECT_NAME}
  road_user_stop_module_parameters
)

# Suppress deprecated warnings only for the generated parameter library
target_compile_options(road_user_stop_module_parameters INTERFACE
  -Wno-error=deprecated-declarations
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  # Add utils test
  ament_add_gtest(test_utils
    test/test_utils.cpp
    src/utils.cpp
  )
  target_link_libraries(test_utils
    ${${PROJECT_NAME}_LIBRARIES}
  )
  target_include_directories(test_utils PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  )
endif()

ament_auto_package(INSTALL_TO_SHARE config)
