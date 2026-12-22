cmake_minimum_required(VERSION 3.14)
project(autoware_perception_rviz_plugin)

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

find_package(Qt5 REQUIRED COMPONENTS Widgets)

set(OD_PLUGIN_LIB_SRC
  src/object_detection/detected_objects_display.cpp
  src/object_detection/tracked_objects_display.cpp
  src/object_detection/predicted_objects_display.cpp
  src/traffic_light/traffic_light_display.cpp
)

set(OD_PLUGIN_LIB_HEADERS
  include/autoware_perception_rviz_plugin/visibility_control.hpp
)
set(OD_PLUGIN_LIB_HEADERS_TO_WRAP
  include/autoware_perception_rviz_plugin/object_detection/detected_objects_display.hpp
  include/autoware_perception_rviz_plugin/object_detection/tracked_objects_display.hpp
  include/autoware_perception_rviz_plugin/object_detection/predicted_objects_display.hpp
  include/autoware_perception_rviz_plugin/traffic_light/traffic_light_display.hpp
)

set(COMMON_HEADERS
  include/autoware_perception_rviz_plugin/object_detection/object_polygon_detail.hpp
  include/autoware_perception_rviz_plugin/object_detection/object_polygon_display_base.hpp
)

set(COMMON_SRC
  src/object_detection/object_polygon_detail.cpp
)

foreach(header "${OD_PLUGIN_LIB_HEADERS_TO_WRAP}")
  qt5_wrap_cpp(OD_PLUGIN_LIB_HEADERS_MOC "${header}")
endforeach()

ament_auto_add_library(${PROJECT_NAME} SHARED
  ${COMMON_HEADERS}
  ${COMMON_SRC}
  ${OD_PLUGIN_LIB_HEADERS}
  ${OD_PLUGIN_LIB_HEADERS_MOC}
  ${OD_PLUGIN_LIB_SRC}
)
target_link_libraries(${PROJECT_NAME}
  rviz_common::rviz_common
  Qt5::Widgets
)
target_include_directories(${PROJECT_NAME} PRIVATE include)

# ✅ 修复：GCC 在 Eigen 头文件内误报 -Wmaybe-uninitialized，被 -Werror 升级为错误
target_compile_options(${PROJECT_NAME} PRIVATE -Wno-error=maybe-uninitialized)

# Settings to improve the build as suggested on https://github.com/ros2/rviz/blob/ros2/docs/plugin_development.md
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")
target_compile_definitions(${PROJECT_NAME} PRIVATE "OBJECT_DETECTION_PLUGINS_BUILDING_LIBRARY")

if(TARGET rviz_ogre_vendor::OgreMain)
  get_target_property(OGRE_INCLUDE_DIRS rviz_ogre_vendor::OgreMain INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${OGRE_INCLUDE_DIRS})
endif()

# Export the plugin to be imported by rviz2
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

autoware_ament_auto_package(
  INSTALL_TO_SHARE
  icons
  meshes
)
