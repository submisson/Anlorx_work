cmake_minimum_required(VERSION 3.14)
project(autoware_traffic_light_rviz_plugin)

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

find_package(Qt5 REQUIRED Core Widgets)
set(QT_LIBRARIES Qt5::Widgets)

# Enable Qt MOC and include current dir for Qt headers
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)

# Recursively collect all .cpp and .hpp files
file(GLOB_RECURSE SRC_FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
)
file(GLOB_RECURSE HDR_FILES
  "${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}/*.hpp"
)

# Create plugin library from all sources
ament_auto_add_library(${PROJECT_NAME} SHARED
  ${SRC_FILES}
  ${HDR_FILES}
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
)

# Suppress specific warnings if desired
# Treat OGRE headers as system headers to suppress warnings
if(TARGET rviz_ogre_vendor::OgreMain)
  get_target_property(OGRE_INCLUDE_DIRS rviz_ogre_vendor::OgreMain INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${OGRE_INCLUDE_DIRS})
endif()

# Export plugin description for RViz
pluginlib_export_plugin_description_file(
  rviz_common
  plugins/plugin_description.xml
)

ament_auto_package(
  INSTALL_TO_SHARE
  plugins
)
