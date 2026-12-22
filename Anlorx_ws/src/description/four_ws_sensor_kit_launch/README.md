# 五路激光雷达点云融合（ROS 2 Humble / C++17）

保留原包名和节点名。请将更新后的包放在 ROS 2 工作空间的 src 目录下，同一工作空间内只保留一份。以下命令在 Ubuntu 22.04 的工作空间根目录执行。

## 编译与测试

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install build-essential python3-colcon-common-extensions libyaml-cpp-dev ros-humble-ament-cmake ros-humble-rclcpp ros-humble-sensor-msgs ros-humble-tf2-ros ros-humble-ros2launch
colcon build --packages-select four_ws_sensor_kit_launch --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select four_ws_sensor_kit_launch
colcon test-result --verbose
```

## 启动雷达融合

```bash
ros2 launch four_ws_sensor_kit_launch lidar.launch.xml use_sim_time:=true
```

仿真时需要 /clock。使用系统时间时改为 false。输入为 /sensing/lidar/l1/pointcloud_before_sync 至 l5 对应的五路 sensor_msgs/msg/PointCloud2。需要外部驱动或 CARLA 提供数据，并由 robot_state_publisher 等提供各输入 frame_id 到 base_link 的固定 TF。仅采用最新外参，无运动补偿。直接 ros2 run four_ws_sensor_kit_launch merge_mid360_clouds 时默认不加载裁剪文件。

在另一个已加载环境的终端检查输出。

```bash
ros2 topic info -v /sensing/lidar/concatenated/pointcloud
ros2 topic echo /sensing/lidar/concatenated/pointcloud --field header --qos-reliability best_effort --once
```

输入和输出均使用 Best Effort。专用执行器接收五路消息指针。融合线程取最新完整组，查询 TF，转换坐标并裁剪。独立的发布线程只保留一个待发结果，发送前复查帧龄。输出 DDS 队列深度为 1。缺一路就等待，不复用已融合的帧。重复时间戳和短时间内倒序到达的帧会被丢弃，流中断超过缓存有效期后允许从更早的时间戳重新开始。输出使用组内最新时间。TF 查询失败或点云格式错误时整组丢弃。无效强度置零，无效坐标被过滤。

| 参数 | 通用默认值 | 作用 |
| --- | --- | --- |
| `input_qos_depth` | 2 | 每路 DDS 订阅队列深度 |
| `queue_size` | 3 | 每路融合缓存中的最大帧数 |
| `sync_tolerance_sec` | 0.075 | 同组最早和最晚采集时间允许相差的秒数 |
| `max_queue_age_sec` | 0.25 | 点云到达融合节点后可用于发布的最长秒数 |
| `max_stamp_age_sec` | 0.0 | 采集时间与节点时钟允许相差的秒数，0 表示关闭检查。实车配置为 0.20。 |

实车 V4 的两个驱动按同一主机的 100 ms 收包窗口组帧，融合要求五路时间戳完全相同。输入深度 1，每路配对缓存上限 2，配对至发送的最大等待时间 0.10 秒。在实车主机另开终端运行 `ros2 run four_ws_sensor_kit_launch check_lidar` 验收六个话题。通用默认值和仿真配置另行保留。

开启最新帧优先后，算力不足时会降低融合输出频率。每次输出仍包含来自五路的新帧，输出频率由共同有效组的到达频率和处理速度决定。订阅端请选择兼容的 Best Effort QoS。实车的编译、对照启动及诊断见上层 `autoware_launch` 包的 `REAL_4WS.md`。

融合参数 `output_format` 决定输出布局，两种格式均为小端、每点 16 字节。

- `xyzi` 为默认值，x、y、z 和 intensity 均为 FLOAT32。
- `xyzirc` 供 Autoware 实车定位和感知使用。前三个坐标仍为 FLOAT32，偏移 12、13、14 依次为 intensity（UINT8）、return_type（UINT8）、channel（UINT16）。强度限制在 0 到 255 并四舍五入。线号按 channel、ring、line 的顺序取首个存在的字段。缺失的线号和回波类型填 0，Livox tag 不作为回波类型。

两份 crop_box_filter_*.param.yaml 沿用原包相同的范围，单位为米。请按实际车辆核对。变换后落在任一框内或边界上的点均被删除。

## Autoware 集成

实车 V5 通过 `autoware_launch/launch/real_4ws.launch.xml` 接入。共享容器时，感知输入 `/sensing/lidar/concatenated/perception` 与公开融合话题 `/sensing/lidar/concatenated/pointcloud` 使用相同的完整数据。RViz 使用 `/sensing/lidar/concatenated/preview`，默认最多 16000 点。三个分支独立发送。感知输入专线应仅供容器内组件使用，外部工具测公开话题。

在已加载 Autoware 消息类型的车载主机上，定位稳定后依次运行 `ros2 run four_ws_sensor_kit_launch check_lidar` 和 `ros2 run four_ws_sensor_kit_launch check_perception`。后者适用于默认实车聚类配置和 Cyclone DDS 的 CDR1 消息。说明见 autoware_launch 包中的 REAL_4WS.md。

启用 BUILD_TESTING 时可运行 `ros2 run four_ws_sensor_kit_launch bench_branches`。它在 10 秒内产生 100 组五路模拟点云，人为让一个发送线程每帧休眠 200 ms，检查另外两路能否及时接收。这里只测试同步、融合和发送队列，无需雷达或 DDS。

保留原 sensing.launch.xml 和 imu.launch.xml。完整启动需要外部 autoware_imu_corrector、autoware_vehicle_velocity_converter 和配套车辆描述环境。按原接口由上层传入 vehicle_mirror_param_file，原 sensing.launch.xml 未将此参数转给融合节点。单独启动 lidar.launch.xml 可用 crop_box_filter_mirror_param_path 指定含 min_x、max_x 等六项边界的 YAML。IMU 相对话题继承上层命名空间。

## 独立算法测试

在包目录运行 `g++ -std=c++17 -O2 test/core.cpp -o /tmp/mid360_test && /tmp/mid360_test`。该测试覆盖最新组选择、缓存深度、过期、乱序、单路中断、时间回退、输出格式、TF 数学运算和裁剪。它使用模拟消息结构，ROS 通信、启动和 TF 监听需要在 ROS 2 环境中另行验证。
