cmake_minimum_required(VERSION 3.14)
project(autoware_planning_validator_rear_collision_checker)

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

pluginlib_export_plugin_description_file(autoware_planning_validator plugins.xml)

### Compile options
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wno-error=deprecated-declarations)
endif()

include_directories(
  ${autoware_planning_validator_INCLUDE_DIRS}
)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

generate_parameter_library(rear_collision_checker_node_parameters
  param/rear_collision_checker_node_parameters.yaml
)

target_link_libraries(${PROJECT_NAME}
  ${autoware_planning_validator_LIBRARIES}
  rear_collision_checker_node_parameters
)

ament_auto_package(INSTALL_TO_SHARE config)
