control/
│
├── trajectory_tracking/                    # 轨迹跟踪
│   ├── autoware_trajectory_follower_base
│   ├── autoware_trajectory_follower_node
│   ├── autoware_mpc_lateral_controller
│   ├── autoware_pid_longitudinal_controller
│   ├── autoware_pure_pursuit
│   └── autoware_smart_mpc_trajectory_follower
│
├── command_gate/                           # 指令仲裁
│   ├── autoware_vehicle_cmd_gate
│   ├── autoware_control_command_gate
│   └── autoware_stop_mode_operator
│
├── mode_management/                        # 状态与模式管理
│   ├── autoware_shift_decider
│   └── autoware_operation_mode_transition_manager
│
├── external_control/                       # 外部控制
│   ├── autoware_joy_controller
│   └── autoware_external_cmd_selector
│
├── safety_monitoring/                      # 安全监控
│   ├── autoware_autonomous_emergency_braking
│   ├── autoware_collision_detector
│   ├── autoware_control_validator
│   ├── autoware_lane_departure_checker
│   ├── autoware_obstacle_collision_checker
│   ├── autoware_predicted_path_checker
│   └── autoware_spheric_collision_detector
│
└── performance_analysis/                   # 性能分析
    └── autoware_control_performance_analysis
