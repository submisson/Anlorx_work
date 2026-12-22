cmake_minimum_required(VERSION 3.14)
project(autoware_freespace_planner)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(freespace_planner_node SHARED
  src/autoware_freespace_planner/freespace_planner_node.cpp
  src/autoware_freespace_planner/utils.cpp
  src/autoware_freespace_planner/costmap_fusion.cpp
)

rclcpp_components_register_node(freespace_planner_node
  PLUGIN "autoware::freespace_planner::FreespacePlannerNode"
  EXECUTABLE freespace_planner
)

if(BUILD_TESTING)
  add_executable(test_costmap_fusion_core_standalone test/test_costmap_fusion_core_standalone.cpp)
  target_include_directories(test_costmap_fusion_core_standalone PRIVATE include)
  target_compile_features(test_costmap_fusion_core_standalone PRIVATE cxx_std_17)
  add_test(NAME test_costmap_fusion_core_standalone COMMAND test_costmap_fusion_core_standalone)
  ament_add_ros_isolated_gtest(test_${PROJECT_NAME}
    test/test_freespace_planner_node_interface.cpp
    test/test_freespace_planner_utils.cpp
    test/test_freespace_planner.cpp
    test/test_costmap_fusion.cpp
  )
  target_link_libraries(test_${PROJECT_NAME}
    freespace_planner_node
  )
endif()

autoware_ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
