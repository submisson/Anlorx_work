localization/
│
├── coordinate_transformation/            # 坐标转换
│   └── autoware_geo_pose_projector
│
├── pose_initialization/                  # 定位初始化
│   ├── autoware_pose_initializer
│   └── autoware_pose_initialization_requester
│
├── pose_estimation_management/            # 定位源管理
│   ├── autoware_pose_estimator_arbiter
│   └── autoware_pose_covariance_modifier
│
├── localization_utils/                   # 定位公共算法
│   └── autoware_localization_util
│
└── safety_monitoring/                    # 定位安全监控
    ├── autoware_localization_error_monitor
    └── autoware_pose_instability_detector
