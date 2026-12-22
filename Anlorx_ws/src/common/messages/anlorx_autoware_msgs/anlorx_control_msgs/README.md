# Anlorx 四轮独立转向与驱动

自由区域、路网混合导航、托盘取卸任务及货叉标定见 [four_ws 规划和作业说明](../../../../planning/scenario_management/anlorx_four_ws_planner/README.md)。横移使用 `CRAB=2`，`lateral_velocity_mps` 向左为正，允许小幅纵向和偏航修正。货叉授权字段 `fork_request` 只在停车作业阶段有效。

`four_ws_vehicle` 使用前后轴中点作为 `base_link` 的平面原点。X 轴向前，Y 轴向左，逆时针为正。规划仍使用 Autoware 的路线和轨迹类型。控制器、指令门和底盘适配器统一使用 `anlorx_control_msgs/msg/AnlorxControl`，带预测时域的接口使用 `AnlorxControlHorizon`。这次接口变更需要重新编译所有依赖包，外部节点、录包回放和桥接配置也要按新类型更新。

## 道路任务与泊车

启动模型 `four_ws_vehicle` 时，规划启动文件选择 `mission_planner_four_ws.param.yaml`，启用 `four_wheel_steering`。其他模型默认关闭。对道路及路肩内的有效目标，任务规划保留请求的 XY，以所在车道的切向角规划进场。原始目标通过 `AnlorxGoal.target_goal` 保留，`route_goal` 表示进场目标。仍检查道路连通性、车辆轮廓与可行驶区域。停车场和车位沿用原规划逻辑，前进、倒车都使用四轮控制。

1. 常规跟踪使用 MPC 或 Pure Pursuit 配合 PID。接近道路终点 0.8 m 内、车速不高于 0.25 m/s 时，轨迹跟踪节点检查路线标识、时间戳、场景和剩余停车点，满足条件后以至多 0.20 m/s 接近目标。遇到提前停车点不能越过。
2. 以定位给出的 `base_link` 到目标的平面欧氏距离为准。进入 0.03 m 半径后停止平移。里程计和轮速反算均确认线速度不超过 0.01 m/s、角速度不超过 0.01 rad/s，连续静止 0.25 s 后才允许旋转。
3. 旋转前及旋转中检查占据栅格。覆盖车体完整旋转范围并外扩 0.10 m。栅格超过 0.5 s、存在未知或占用格、区域超出地图或反馈失效时保持停车。按最短角误差校正，指令上限 0.30 rad/s。旋转后漂出 3 cm 时停车，需重新评估定位和路线。
4. 位置和航向同时达标且车辆持续静止才报告 `ARRIVED`。默认 `terminal_yaw_tolerance_rad=0.034906585`（约 2°），`arrival_check_duration=1.0` s。3 cm 是控制与验收阈值，实车精度还取决于定位、时间同步、轮胎滑移、制动响应和标定。

## 消息与话题

| 话题 | ROS 2 类型 | 用途 |
| --- | --- | --- |
| `/planning/mission_planning/anlorx_goal` | `anlorx_control_msgs/msg/AnlorxGoal` | 任务规划发布原始目标、进场目标、路线 UUID、容差和启用状态 |
| `/control/command/control_cmd` | `anlorx_control_msgs/msg/AnlorxControl` | 指令门输出，适配器订阅 |
| `/vehicle/command/four_wheel_cmd` | `anlorx_control_msgs/msg/AnlorxFourWheelCommand` | 适配器发布，底盘执行 |
| `/vehicle/status/four_wheel_status` | `anlorx_vehicle_msgs/msg/AnlorxFourWheelStatus` | 底盘发布四轮实测值 |
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | 纵向速度、横向速度和偏航角速度 |
| `/vehicle/status/steering_status` | `autoware_vehicle_msgs/msg/SteeringReport` | 供跟踪控制使用的等效转角 |
| `/vehicle/status/wheel_twist` | `geometry_msgs/msg/TwistWithCovarianceStamped` | 反算的车身速度及协方差 |

### 指令分解

- `ACKERMANN=0`。使用 `AnlorxLongitudinal.velocity`（车身中心有符号速度，m/s）与 `AnlorxLateral.virtual_steering_angle_rad`（等效单轨转角 δ），`yaw_rate_radps` 必须为零。纵向消息还提供 `acceleration`、`jerk`，横向消息提供 `virtual_steering_rate_radps`。曲率 κ = tan(δ) / L，角速度 ω = vκ，前后轴中心的转角分别为 ±atan(Lκ / 2)。
- `ROTATE=1`。纵向速度为零，`yaw_rate_radps` 表示原地旋转角速度。四轮先转到各自圆周切线方向，确认转角到位后才允许驱动。
- 每个轮心 (x, y) 的平面速度为 (v − ωy, ωx)。适配器计算轮角和有符号轮速，将转角限制在 ±90° 的等价解内。任一轮超速时四轮同比例降速，保持运动曲率。四个字段依次为 `front_left`、`front_right`、`rear_left`、`rear_right`，每轮包含 `steering_angle_rad`（rad）和 `drive_velocity_radps`（轮端 rad/s）。
- 默认轴距 1.2165 m、轮距 0.68 m、轮半径 0.175 m、等效转角上限 0.7 rad、轮速上限 8.571428 rad/s。名义几何下原地旋转需要约 60.8° 的实际轮角。Gazebo 使用 URDF 轮心坐标。实车需核对机械限位、负载轮径、轮心坐标、编码器零点及正负方向。

### 反馈与底盘职责

`anlorx_four_wheel_control_adapter` 从同一时刻的四组实测转角和轮速，用最小二乘法恢复车身速度与角速度。转角反馈由四轮无侧滑约束估算，纯旋转时等效单轨角无定义，反馈取零。每轮的 `steering_angle_valid`、`drive_velocity_valid`、`healthy` 和 `ready` 必须为真，`fault_code` 必须为零。使用采样时间和 `header.frame_id=base_link`。无效、过期或互相矛盾的反馈会触发停车。

实车 CAN 或串口驱动负责执行四轮指令、返回同步测量、处理 `/control/control_mode_request` 与 `/control/command/gear_cmd`、发布 `/vehicle/status/control_mode` 和 `/vehicle/status/gear_status`，并独立执行急停与超时停车。适配器要求自动模式、挡位与速度方向一致、`/control/command/emergency_cmd` 已解除急停。旋转要求 DRIVE 挡。上述状态、控制和四轮反馈须小于 200 ms。驱动必须检查 `valid_until`，通信中断或过期时停止驱动，禁止继续执行上次速度。

## 构建与验证

在已安装 ROS 2 和 Autoware 依赖的工作空间根目录执行。消息布局变化后建议使用新的构建和安装目录。

```bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select anlorx_four_wheel_control_adapter autoware_vehicle_info_utils autoware_mission_planner_universe autoware_trajectory_follower_node
colcon test-result --verbose
ros2 launch autoware_launch gazebo_4ws.launch.xml with_autoware:=true
```

Gazebo 车辆接口内置同一适配器。实车通过 `four_ws_vehicle_launch` 的车辆接口启动适配器。仅在没有其他适配器运行时才单独执行下列启动命令。

```bash
ros2 launch anlorx_four_wheel_control_adapter four_wheel_control_adapter.launch.xml
ros2 topic info /vehicle/command/four_wheel_cmd --verbose
ros2 topic echo /planning/mission_planning/anlorx_goal --qos-durability transient_local
```

验收时确保四轮命令只有一个发布者。在空旷道路上分别设置与车道相差 0°、90°、接近 ±180° 的目标，记录原始目标、定位、实际轮速、指令与到达状态。检查先停车再旋转、最终 XY 和航向误差、停车持续时间。另测提前停车、栅格受阻、反馈中断、急停和倒车泊车。实车上车前应在受控场地独立测量实际位置误差。
