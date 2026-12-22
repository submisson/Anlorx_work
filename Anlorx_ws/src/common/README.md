common/
│
├── core_utils/                            # 基础工具库
│   ├── autoware_universe_utils
│   ├── autoware_time_utils
│   ├── autoware_vehicle_info_utils
│   └── managed_transform_buffer
│
├── communication/                        # 通信和接口
│   ├── autoware_agnocast_wrapper
│   ├── autoware_component_interface_specs
│   ├── autoware_component_interface_specs_universe
│   ├── autoware_component_interface_utils
│   └── tier4_api_utils
│
├── messages/                             # 消息定义
│   └── tier4_autoware_msgs
│
├── motion_safety/                        # 运动与安全算法
│   ├── autoware_motion_utils
│   ├── autoware_boundary_departure_checker
│   └── autoware_deprecated_boundary_departure_checker
│
├── perception_utils/                     # 感知公共算法
│   ├── autoware_object_recognition_utils
│   ├── autoware_point_types
│   ├── autoware_grid_map_utils
│   └── muSSP
│
├── gpu_acceleration/                     # GPU 加速
│   ├── autoware_cuda_dependency_meta
│   ├── autoware_cuda_utils
│   ├── autoware_tensorrt_common
│   ├── cuda_blackboard
│   ├── negotiated
│   └── bevdet_vendor
│
├── utility_nodes/                        # 辅助计算节点
│   ├── autoware_goal_distance_calculator
│   └── autoware_path_distance_calculator
│
├── testing/                              # 测试工具
│   ├── autoware_fake_test_node
│   └── autoware_test_utils
│
├── system_design/                        # 系统设计与调试
│   ├── autoware_system_designer
│   ├── autoware_universe_designs
│   └── autoware_component_interface_tools
│
└── README.md
