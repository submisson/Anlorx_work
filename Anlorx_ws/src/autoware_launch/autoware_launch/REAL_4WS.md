# 四轮独立转向实车启动（ROS 2 Humble）

在 Ubuntu 22.04 上准备好本工程的 Autoware 依赖、can_msgs、Livox SDK2、RoboSense rs_driver 和串口访问权限。在 Anlorx_ws 目录执行以下命令。若从 ROS 1 切换工作区，请使用新的构建目录。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to autoware_launch
source install/setup.bash
colcon test --packages-select can_client can_connect anlorx_four_wheel_control_adapter
colcon test-result --verbose
ros2 launch autoware_launch real_4ws.launch.xml --show-args
```

## 启动顺序

1. 先在架空车轮、急停可用的条件下只收反馈。硬件模式不需要地图，不会启动规划和控制。
2. 核对四轮角度、轮速正负号和传感器时间戳，检查点云拼接及坐标系。
3. 准备楼层数据后启动全栈。使用实车时间，默认关闭 GNSS 和交通灯识别。用 RViz 设定实际初始位姿。只有明确指定路线文件时才会请求设置路线。
4. 现场核实授权帧 ID、急停和下位机通信超时停车后，再在受控场地启用发送。启动本身不请求自动驾驶。

```bash
# 硬件联调，可加 sensing:=false 单独调底盘，或 start_vehicle_interface:=false 单独调传感器
ros2 launch autoware_launch real_4ws.launch.xml with_autoware:=false

# 在另一个已加载工作区的终端核对
ros2 topic echo /can_box_raw --once
ros2 topic echo /vehicle/status/four_wheel_status --once
ros2 topic hz /sensing/imu/imu_data
ros2 topic hz /sensing/lidar/concatenated/pointcloud
ros2 topic echo /sensing/lidar/concatenated/pointcloud --field fields --qos-reliability best_effort --once
ros2 run tf2_ros tf2_echo base_link rslidar

# 完整启动，仍为只接收
ros2 launch autoware_launch real_4ws.launch.xml
# 自选路线，文件名相对于地图目录
ros2 launch autoware_launch real_4ws.launch.xml route_file:=route.yaml
```

入口依次执行 real_4ws_setup、real_4ws_vehicle、real_4ws_sensing，随后由 autoware.launch.xml 拉起系统、地图、定位、感知、规划、控制、API 和 RViz。各模块可通过 system、map、localization、perception、planning、control、api、rviz 单独控制。传感器与车辆已在外层启动，内层不再重复启动。沿用本包内的四轮短轴距规划参数。运行实车不需要 Gazebo、CARLA、仿真时钟或位姿桥接。运行原仿真入口时需另外构建对应仿真包。

## 全局与局部栅格地图（V7）

已安装 V6 的车辆可合并 fusion_lidar_v6_to_v7.zip。先备份工作区，将增量包按目录合并到 Anlorx_ws/src。完整包提供十个功能包，仍依赖车端其余 Autoware 工程。通过 `colcon list --base-paths src` 查找对应包的原目录，避免安装多个副本。保留现场 IP、外参、地图和自定义配置。

使用 Ubuntu 22.04 和 Humble，先停止上一轮程序。在 V6 工作区根目录编译三个包。沿用本地工作空间的安装方式。完整安装还需构建 autoware_map_loader 和后文 V5 的雷达、感知及定位包。

```bash
cd ~/Anlorx_work/Anlorx_ws
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
colcon build --symlink-install --cmake-force-configure --packages-select \
  autoware_costmap_generator tier4_planning_launch autoware_launch \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select autoware_costmap_generator --ctest-args -R costmap_generator --output-on-failure
colcon test-result --verbose
ros2 pkg prefix autoware_costmap_generator
ros2 pkg prefix tier4_planning_launch
ros2 launch autoware_launch real_4ws.launch.xml enable_tx:=false
```

保持车辆静止，先检查全局图，再用 RViz 设定实际初始位姿。定位稳定后，在另一个终端使用相同的 ROS_DOMAIN_ID、RMW 和 Cyclone DDS 配置，运行约 10 秒的只读检查。保留现场已有的 CYCLONEDDS_URI。

```bash
cd ~/Anlorx_work/Anlorx_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  export CYCLONEDDS_URI="file://$(ros2 pkg prefix --share autoware_launch)/config/real_4ws/cyclonedds.xml"
fi
ros2 run autoware_launch check_4ws_maps.py
```

| 话题 | 预期结果 |
| --- | --- |
| `/map/global_grid_map` | 原始静态占据图。当前日志中的 floor1 为 2033 × 2360，每格 0.05 米 |
| `/map/global_costmap` | 同尺寸静态代价图。启用车道或停车区掩膜时，等待 /map/vector_map 后发布 |
| `/planning/scenario_planning/parking/costmap_generator/occupancy_grid` | 定位和感知就绪后，按 10 Hz 定时器生成的 OccupancyGrid，供 RViz Map 使用 |
| `/planning/scenario_planning/parking/costmap_generator/grid_map` | 同一轮更新的多层 GridMap。显示全部图层需使用支持 grid_map_msgs 的插件 |

两个静态话题均为 Reliable、Transient Local、深度 1。检查收到至少一帧且两张地图几何一致即可。实车默认每 500 ms 检查新加入的 Volatile 订阅端，同一话题按批补发一次，原时间戳不变。补发也会到达原订阅者。不要用持续频率衡量静态图。RViz 固定坐标为 map，默认显示 Map 下的 Global Costmap 和 Planning → ScenarioPlanning → Parking 下的 Local Costmap。查看原始图时请关闭 Global Costmap，再勾选 Global Grid (raw)。

实车连续模式在 parking 命名空间中使用独立进程，停车容器中只保留原 freespace_planner。新进程应打印 `Local costmap V7 mode=continuous`、完整输出话题名和输入话题。若日志仍显示 costmap_generator 被加载到 parking_container，请检查参数、三个包的安装路径和工作区加载顺序。关闭 continuous_local_costmap 会恢复原停车激活条件和容器加载方式。保留原有规划、控制和雷达输入。

定位成功后检查 `Local costmap rates` 中的 output_hz、max_gap_ms 和 readers。感知的 Grid rates 和局部图的 Local costmap rates 分别统计不同节点。检查脚本在接收端统计两路局部图的频率和最大间隔，预期各一个发布者、接近 10 Hz。输入话题的发布者数量仅表示发现了端点，无法证明消息持续到达。

正常时用去地点云和预测目标，空目标列表有效。实车默认启用 use_perception_grid_fallback。某路缺失、过期或采集时刻的 TF 不可用时，保留其他有效层，用 /perception/occupancy_grid_map/map 补充障碍信息。备用图须在 map 坐标系、轴向对齐、覆盖整个局部窗口，且在 input_timeout_sec（默认 0.5 秒）内。每个局部格检查覆盖到的感知格，未知值 -1、50 和高于 50 的值都按障碍处理。此方式更保守，可能减少可通行范围，无法恢复缺失的预测目标信息。grid_fallback 是统计窗口内使用备用图的次数。持续使用时检查 points_ok、objects_ok 和上游数据，确认地图与实际障碍一致后再进行车辆运动测试。

若备用图也不合格，日志打印 Local costmap paused 并暂停发布。路网或车辆定位 TF 未就绪时打印 Local costmap waiting for。保留道路和停车区域约束，不会在无定位时发布空白地图。输入恢复后自动继续。

```bash
ros2 topic echo /map/global_grid_map nav_msgs/msg/OccupancyGrid --qos-durability transient_local --qos-reliability reliable --once --field info
ros2 topic echo /map/global_costmap nav_msgs/msg/OccupancyGrid --qos-durability transient_local --qos-reliability reliable --once --field info
ros2 param get /map/grid_map_loader replay_for_volatile_subscribers
ros2 param get /planning/scenario_planning/parking/costmap_generator continuous_update
ros2 param get /planning/scenario_planning/parking/costmap_generator use_perception_grid_fallback
ros2 topic info -v /planning/scenario_planning/parking/costmap_generator/occupancy_grid
ros2 run tf2_ros tf2_echo map base_link
ros2 topic hz /perception/obstacle_segmentation/pointcloud
ros2 topic hz /perception/object_recognition/objects
ros2 topic hz /planning/scenario_planning/parking/costmap_generator/occupancy_grid
```

逐条执行上述诊断命令，持续输出的命令用 Ctrl+C 结束。全局节点需要 map 和 launch_grid_map，局部节点需要 planning 及预设中的 launch_parking_module。实车入口增加 `continuous_local_costmap:=false` 可恢复原停车激活条件，`replay_static_grid:=false` 可关闭普通订阅端补发。两个开关互相独立。V5 的雷达、感知与定位启动标识保持不变。

## 楼层数据

默认查找与 Anlorx_ws 同级的 Anlorx_data/floor1。也可以指定 map_path:=/绝对路径/Anlorx_data/floor1。使用以下文件名或相应参数。

| 文件 | 用途 |
| --- | --- |
| pointcloud_map.pcd | 点云，pointcloud_map_file 可指定其他文件或分片目录 |
| pointcloud_map_metadata.yaml | 点云分片元数据 |
| lanelet2_map.osm | 路网，lanelet2_map_file 可修改 |
| map_projector_info.yaml | 地图投影信息 |
| grid_map.yaml 和 image 指向的图像 | 栅格，grid_map_file 可修改 |
| route.yaml | 可选任务路线，route_file 默认为空 |

路线 YAML 使用 map 坐标，每个点依次为 x、y、z（米）和 yaw（弧度）。下例仅演示格式，不能直接用于实车。

```yaml
frame_id: map
waypoints:
  - [1.0, 2.0, 0.0, 0.0]
goal: [3.0, 2.0, 0.0, 0.0]
```

路线节点等待 /api/routing/state 为 UNSET 后只调用一次 /api/routing/set_route_points，已有路线时退出。不会覆盖当前任务或自动切换驾驶模式。任务点必须与地图投影、实际可通行路径一致。

## 传感器

- INS 默认 imu_port:=/dev/imu 和 imu_baudrate:=230400，输出车体系原始数据，经过 IMU 校正得到 /sensing/imu/imu_data。
- 主雷达默认沿用 rslidar_sdk 的在线 RSHELIOS 配置，端口 6699、7788，融合输入话题为 /sensing/lidar/l1/pointcloud_before_sync。rslidar_config 可替换。rslidar 初始与顶部 mid360_l1 安装位重合。
- 一份 livox_ros_driver2 多雷达配置生成四路 PointCloud2。主机默认 192.168.86.10，设备 .201、.202、.203、.204 依次按左前 L2、左后 L3、右前 L4、右中 L5 假定。修改 livox_config 和 livox_output 时两处 IP 要一致。输出映射见 config/real_4ws/mid360_output.json。
- 安装位采用 four_ws_sensor_kit_description/config/sensor_kit_calibration.yaml 中的 CAD 初值。上车前按光学中心实测校准。驱动外参保持零，避免重复旋转。实车默认按同一个 100 ms 主机收包时间窗组帧，缺一路时这一窗不发布。通过 merger_param_path 可替换合并配置。
- 实车融合配置 `config/real_4ws/cloud_merger.param.yaml` 使用 `output_format: xyzirc`。自定义 `merger_param_path` 时也请保留此项。公开融合点云与感知专用输入均应依次包含 x、y、z、intensity、return_type、channel 六个字段，每点 16 字节。若仍只有四个字段，请核对当前工作区的 four_ws_sensor_kit_launch 和 autoware_launch 是否均已重新编译并加载。
- FAST_LIO 继续使用原驱动话题。融合点云只保留整帧时间戳，不含驱动的逐点 timestamp。主雷达 ring 和 MID-360 line 映射为 channel，未提供的 return_type 置 0（未知）。

### 五路原始点云、感知与初始定位验收（V5）

V5 的雷达、感知与定位部分包含下方编译命令中的七个源码包，依赖现有 Autoware 工程。压缩包按 Anlorx_ws 的 src 相对路径组织。先解压到工作空间外的临时目录，运行 `colcon list --base-paths src` 检查包名和目录。融合包位于 description 下，两个驱动位于 sensing/SDK 下。目录不同时按包名合并到原目录。请勿在 src 下保留重复包。备份并保留现场 IP、端口、外参、地图与自定义配置。RS 的 src/rs_driver 子目录包含实车分帧逻辑。

在已有实车依赖和其他包的 Ubuntu 22.04 工作空间根目录运行。若当前工作区采用其他安装方式，沿用原构建参数。

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  rslidar_sdk livox_ros_driver2 four_ws_sensor_kit_launch autoware_launch \
  pointcloud_to_laserscan autoware_probabilistic_occupancy_grid_map autoware_ndt_scan_matcher \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select four_ws_sensor_kit_launch livox_ros_driver2 rslidar_sdk \
  pointcloud_to_laserscan autoware_probabilistic_occupancy_grid_map autoware_ndt_scan_matcher
colcon test-result --verbose
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
share=$(ros2 pkg prefix --share autoware_launch)
echo "$share"
grep '4WS V5' "$share/launch/components/real_4ws_setup.launch.py"
grep 'ndt_startup_workers' "$(ros2 pkg prefix --share autoware_ndt_scan_matcher)/launch/ndt_scan_matcher.launch.xml"
ros2 pkg executables four_ws_sensor_kit_launch | grep check_perception
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  export CYCLONEDDS_URI="file://$share/config/real_4ws/cyclonedds.xml"
fi
sysctl net.core.rmem_max net.core.wmem_max
ros2 launch autoware_launch real_4ws.launch.xml perception:=true enable_tx:=false \
  lidar_intra_process:=true lidar_share_container:=true lidar_cyclone_profile:=true \
  ndt_startup_workers:=4 log_grid_rates:=true
```

在车载主机的另一个终端运行以下命令。保持车辆静止、发送关闭，等定位和感知稳定后测量。不要同时运行多份测频工具。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# 已有现场配置时请在两个终端使用同一个 CYCLONEDDS_URI。
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  export CYCLONEDDS_URI="file://$(ros2 pkg prefix --share autoware_launch)/config/real_4ws/cyclonedds.xml"
fi
ros2 component list
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
ros2 topic info -v /sensing/lidar/concatenated/perception
ros2 run four_ws_sensor_kit_launch check_lidar
ros2 run four_ws_sensor_kit_launch check_perception
```

程序在独立进程中使用 Best Effort、深度 1 订阅 L1 至 L5 和融合输出，预留约 3 秒发现时间，连续统计 60 秒，末尾再等 1 秒。每路按同一段时间内收到的不同时间窗数计算 unique_hz。六路均应为 10.00，且 complete_windows=600/600 PASS。程序同时检查重复、乱序、偏离 100 ms 边界、空点云以及帧龄不在 [100, 200) ms 内的消息，失败时退出码为 1。max_gap_ms 表示实测相邻接收间隔的最大值，应结合帧龄检查抖动。可追加 `--ros-args -p duration_sec:=300` 检查 5 分钟。自定义话题时用 ROS 重映射指定实际输入。外部订阅会增加 DDS 传输负载，需同时观察节点统计。

#### 开启感知后的验证

1. 启动应显示 4WS V5、LiDAR V5、IPC=on、CYCLONEDDS_URI=set 和 NDT V5。核对 launch_share 的安装路径。容器列表中两套驱动、mid360_cloud_merger、定位预处理和感知点云组件应在 /pointcloud_container 内。若显示旧版本或独立容器，请核对加载的工作空间、启动参数和已安装的 launch 文件。
2. 共享容器模式把完整点云复制一份送至 `/sensing/lidar/concatenated/perception`。公开话题 `/sensing/lidar/concatenated/pointcloud` 保留完整数据。RViz 使用 `/sensing/lidar/concatenated/preview`，预览最多 16000 点。三路都保留原帧头，发送线程和待发槽相互独立。外部程序请订阅公开话题，避免把感知专线重新引入跨进程 DDS 传输。关闭共享或 IPC 后，感知自动改读公开话题。
3. 先不启动额外订阅工具，记录定位完成后至少 60 秒的统计。LiDAR rates 的 input_hz、built_hz、output_hz、perception_feed_hz 应长期接近 10，perception_feed_ipc 应大于零。replaced_outputs、late_returns、perception_feed_drops、perception_feed_late 应为零。perception_feed_hz 只统计供给。Grid rates 的 matched_hz 和 output_hz 应接近 10，missing_tf 应为零。启动前缺 map 到 base_link 变换时跳过该帧，实车共用一次精确时间戳查询，等待参数为 10 ms。若定位后仍反复缺失，检查 TF 发布时延和时钟。可用 log_grid_rates:=false 关闭栅格统计。
4. 在同机依次执行上面的两个验收程序。check_perception 使用 Best Effort、深度 1 和 CDR1 帧头读取默认的公开融合点云、占据栅格、最终障碍点云、聚类检测和预测目标。前四路必须每个 100 ms 窗口都出现同一采集时间戳，60 秒应有 600/600。目标预测使用独立时钟，仅在统计边界容许相差一帧。每路均检查重复、乱序、最大到达间隔和帧龄。以 200 ms 为本次验收上限，时间窗模式的帧龄至少为 100 ms。程序只检查时序，场景检测准确率和定位精度须另行核对。更换检测模型时请重映射聚类检测话题或按实际输出单独验证。不能用跟踪定时器的 10 Hz 替代点云和聚类频率。
5. 静止、急停可用且发送关闭时，用相同地图、相近初始位姿和相同感知配置对比 ndt_startup_workers:=1 与 4，分别记录冷启动和热启动。NDT init 显示 map_ms、search_ms、total_ms、score 和 reliable。用 Call align server 到 align server succeeded 的间隔复核原日志中的 5.23 秒。保留 200 个候选和原评分阈值 2.3。前 100 个随机候选使用独立匹配器，上限为 ndt.num_threads 和 4 中较小值，后 100 个自适应候选依次计算。并行时会增加匹配器和索引内存开销，浮点结果可能略有差异。核对 reliable=true、地图对齐和持续定位质量。若内存紧张、耗时变差或精度异常，使用 ndt_startup_workers:=1 对照。初始化调试点云只在有订阅时发布一次最佳结果。

#### 实车通信与时间基准

- 默认全栈复用 /pointcloud_container，定位默认读 L1。共享进程内组件故障可能影响同一容器的其他组件。加 `lidar_share_container:=false` 可切回独立的 /real_4ws_lidar_container。仅硬件模式自动使用独立容器。加 `lidar_intra_process:=false` 可做跨进程传输对照。
- 当 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp 且未指定 CYCLONEDDS_URI，实车入口为本次启动的子进程加载 config/real_4ws/cyclonedds.xml。该配置通过 Cyclone DDS 0.10.5 的 XML 规范校验。保留组播发现，用户数据改走单播，不指定网卡或域号。UDP 载荷上限设为 61440 字节，减少同机大点云的发送次数。外接跨机订阅者时，多个单播副本和 IP 分片可能增加流量和丢包，请按现场 MTU、接收主机数和带宽复核。启动时指定 `lidar_cyclone_profile:=false` 可停用自动加载，做对照时第二个终端也请使用相同配置。
- 若已有 CYCLONEDDS_URI，日志会显示 preserving existing CYCLONEDDS_URI，原配置继续生效。已有网卡绑定、Peers、域号等现场配置时请保留它们，并按需合并 General/AllowMulticast、General/MaxMessageSize 和 Internal 下两个套接字设置。不要在同一层重复定义相同配置项。实车主机的启动日志应显示 RMW=rmw_cyclonedds_cpp 和 CYCLONEDDS_URI=set。
- 配置请求 8 MiB 接收、4 MiB 发送套接字缓冲。Linux 可能限制实际值。启动程序只读取上限，不会修改内核。若日志提示 net.core.rmem_max 或 net.core.wmem_max 太低，且车载主机允许临时调整，先停止实车进程并记录原值。只对低于目标值的项目执行 `sudo sysctl -w net.core.rmem_max=8388608` 或 `sudo sysctl -w net.core.wmem_max=4194304`，然后重启节点复测。这会影响整台主机可申请的套接字缓冲上限，重启系统或写回原值可恢复。检查 `nstat -az UdpRcvbufErrors UdpSndbufErrors IpReasmFails` 在测量前后的增量。DDS 返回并不保证外部进程收到数据。
- 五台设备按同一车载主机 Unix 时间的 100 ms 收包窗口组帧，header.stamp 是窗口起点。RS 在 ROS 输出时恢复 SDK 浮点秒对应的整数毫秒边界。五路时间戳必须完全相同，融合继承该时间戳。新旧驱动请勿混用。收包时间对齐无法证明实际激光发射同步，仍有网络排队、设备扫描相位和运动误差。需要硬件采样同步时，先核对设备支持的共同授时、锁定状态和逐点时间，并使用匹配的设备时间分帧配置。本模式未做运动补偿。
- 原始与融合主话题均采用 Best Effort、深度 1。每台 MID-360 独立发送，RS 原生点云另有发送线程。融合收帧、计算和发送分别执行，每路配对缓存上限为两帧，等待不超过 100 ms。每个发送线程最多保留一帧待发，新的覆盖旧的。融合发送前会丢弃距窗口起点已达 200 ms 的结果。进入中间件的在途消息无法撤回。缺路或过载时跳过无法及时完成的时间窗，不复用旧点云。实车专用 real_4ws.rviz 的融合预览和障碍点云显示队列均为 1。
- 沿用实车默认的 livox_realtime_pointcloud=true 和 RSHELIOS 的 100 ms 主机分帧设置。若用其他分帧方式，请同时提供匹配的驱动和 merger_param_path 配置。回放可另配 max_stamp_age_sec 为 0.0。实车验收程序只适用于本版主机时间窗模式。

#### 如何定位失速

| 日志项 | 含义和处理 |
| --- | --- |
| Raw 的 generated_hz 低 | 已生成的非空帧不足。检查收包、设备在线状态、解码线程和 CPU。完全断流时对应发布线程不会输出新统计，结合 input_hz 判断 |
| generated_hz 正常，sent_hz 低 | 检查 replaced、stale、errors 和 max_send_ms，区分待发覆盖、过期、发布异常和驱动转换发送耗时 |
| input_hz 正常，built_hz 低 | 查看 header_age_ms、invalid_or_stale_stamp、expired_inputs、failed_groups、max_build_ms 以及静态 TF。确认五路来自本版驱动且 max_group_span_ms 为 0 |
| built_hz 正常，output_hz 低 | max_publish_ms 是发布调用耗时，replaced_outputs 为发布期间覆盖的待发帧数。max_return_age_ms、max_return_gap_ms、late_returns 反映发布返回时的延迟及连续性 |
| output_hz 正常，进程外验收失败 | 检查 DDS、外部订阅负载和订阅者 QoS。Reliable reader 会列出要求 Reliable 的订阅端，需将点云订阅改为 Best Effort。必要时用 rviz:=false 做负载对照 |

对照测试可分别启动以下命令。停止上一轮后再启动下一轮。只启动驱动时没有融合话题，六路验收仅用于启用了融合的启动方式。

```bash
ros2 launch autoware_launch real_4ws.launch.xml with_autoware:=false \
  start_vehicle_interface:=false launch_lidar_fusion:=false
ros2 launch autoware_launch real_4ws.launch.xml with_autoware:=false \
  start_vehicle_interface:=false launch_lidar_fusion:=true
ros2 launch autoware_launch real_4ws.launch.xml lidar_share_container:=false
```

## 底盘

can_connect 在 can_bind_ip（默认 0.0.0.0）的 can_port（默认 8001）监听原 TCP 转 CAN 盒。实车建议绑定专用网卡并隔离底盘网络。每包 13 字节，首字节为 0x08 或 0x88，其后是 4 字节大端 ID 和 8 字节数据。ROS 2 两端使用 can_msgs/msg/Frame，话题为 /can_box_raw 和 /can_box_cmd。

can_client 只处理 NModel 四轮帧及授权。ROS 轮序为左前、右前、左后、右后，CAN 轮序为左前、左后、右前、右后。0x224 前四字节为轮线速度，后四字节为转角。0x29A 的顺序相反，0x29C 将首字节替换为循环计数。速度单位为 0.01 m/s，零位 100，可表示 -1.00 到 +1.55 m/s。角度单位为度，零位 90。ROS 侧用 rad 和 rad/s，轮半径取自车辆参数。无货叉、灯光或超声波控制。

两个 CAN 节点均默认禁止发送。启用须向总入口同时传入 enable_tx:=true 和 authorization_id:=现场确认的数字。原协议只给出授权特征 01 02 03 04，字节下标 5 为 03，未给出固定 ID。请从底盘协议或只读抓帧中确认，不要猜测。收到新鲜的授权和轮反馈后才能通过 /control/control_mode_request 请求自动模式。急停、挡位、指令和反馈需保持更新，正常指令有效期最多 200 ms。CAN 断链、主机宕机或进程退出时软件无法保证送出停车帧，必须实测下位机看门狗和独立硬件急停。

0x224 不携带独立硬件挡位或轮驱动故障位。gear_status 反映软件选挡，失效时回到软件 PARK，不代表机械驻车。healthy 和 ready 仅反映收到可解码且未过期的轮状态。实际驱动器故障和制动能力需另行确认。
