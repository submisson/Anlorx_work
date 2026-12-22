cmake_minimum_required(VERSION 3.14)
project(autoware_motion_velocity_out_of_lane_module)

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
pluginlib_export_plugin_description_file(autoware_motion_velocity_planner plugins.xml)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_filter_predicted_objects.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}
    ${PROJECT_NAME}
  )
endif()

ament_auto_package(INSTALL_TO_SHARE config)
