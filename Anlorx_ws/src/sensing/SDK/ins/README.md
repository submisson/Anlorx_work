# ASENSING INS Driver — ROS 2 Humble

基于用户提供的 ROS 1 `ASENSING_INS_Driver.zip` 移植。目标平台 Ubuntu 22.04 / ROS 2 Humble，C++17。包名、可执行文件名均为 `ins`，保留原始消息定义 `ASENSING.msg`。

## 1. 安装与编译

将本 ZIP 解压，复制其中的 `ins` 目录到 ROS 2 工作空间的 `src` 下。不要同时放入同名 ROS 1 包。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep ros-humble-rclcpp ros-humble-sensor-msgs ros-humble-geometry-msgs ros-humble-tf2 ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime ros-humble-launch-ros
mkdir -p ~/ros2_ws/src
# 假定在解压后的 ASENSING_ROS2_Humble 目录中
cp -r ins ~/ros2_ws/src/
cd ~/ros2_ws
# 首次配置 rosdep 时才需要 sudo rosdep init；然后 rosdep update
rosdep install --from-paths src/ins --ignore-src -r -y --rosdistro humble
colcon build --symlink-install --packages-select ins
source install/setup.bash
```

串口权限：

```bash
ls -l /dev/imu /dev/ttyUSB0 /dev/ttyACM0 2>/dev/null
sudo usermod -aG dialout "$USER"
```

加入 dialout 后需注销重新登录（或在当前终端运行 `newgrp dialout`，并重新 source 工作空间）。确保无其他节点、串口诊断程序同时读取同一个设备。不需要 ROS 1 serial 包、Boost 或额外串口库。

## 2. 启动

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch ins demo.launch.py port:=/dev/imu baudrate:=230400
```

如果使用 `/dev/ttyUSB0`，可直接 `ros2 launch ins demo.launch.py`。也可以不使用 launch：

```bash
ros2 run ins ins --ros-args -p port:=/dev/imu -p baudrate:=230400 -p frame_id:=base_link
```

使用 YAML（在工作空间根目录）：

```bash
ros2 run ins ins --ros-args --params-file src/ins/config/ins.yaml -p port:=/dev/imu
```

参数在节点启动时读取；修改需要重启。不会发送配置命令给 IMU，也不改变设备固件的输出频率。1 ms 是串口轮询间隔，不代表 1000 Hz 传感器频率。

## 3. 话题

| Topic | ROS 2 type | 内容 |
|---|---|---|
| `/imu_raw` | `sensor_msgs/msg/Imu` | 四元数、rad/s、m/s² |
| `/gps/fix` | `sensor_msgs/msg/NavSatFix` | 经纬度（度）、海拔（m，沿用原协议值）、定位状态 |
| `/INS/ASENSING_INS` | `ins/msg/ASENSING` | 原始自定义惯导字段 |

自定义消息保留原来的所有字段和单位，包括历史字段 `ground_velocity` 实际存放 Down 速度，而不是水平速度。GPS 周尚未获得时为 NaN。ROS 2 Header 不再有 `seq`；自定义消息与原版相同，不新增 Header。IMU 与 GPS 同一帧共享时间戳。每个有效帧分别发布上述三类消息（自定义消息可关闭）。GPS 坐标、定位状态和速度均保留原解码逻辑；GPS 数据的实际更新率可能低于 IMU，话题发布频率不等于 GPS 独立定位频率。

```bash
ros2 topic list -t
ros2 topic echo /imu_raw --once
ros2 topic hz /imu_raw
ros2 topic echo /gps/fix --once
ros2 topic echo /INS/ASENSING_INS --once
ros2 topic info /imu_raw -v
ros2 interface show ins/msg/ASENSING
```

## 4. 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| port | /dev/ttyUSB0 | 串口，可改 /dev/imu |
| baudrate | 230400 | 8N1，无软/硬流控 |
| frame_id | base_link | IMU frame |
| gps_frame_id | 空字符串 | 默认跟随 frame_id，建议按 GPS 天线 TF 设置 |
| imu_topic | /imu_raw | IMU 话题 |
| gps_topic | /gps/fix | GPS 话题 |
| asensing_topic | ASENSING_INS | 相对名放在 /INS/ 下，绝对名直接使用 |
| publish_asensing_msg | true | 发布自定义消息 |
| vehicle_frame_output | true | 保留原车体 x前、y左、z上转换 |
| gps_imu_axis_compatible | false | vehicle_frame_output=false 时启用原旧轴模式 |
| gps_imu_covariance_compatible | false | vehicle_frame_output=false 时启用旧非标准协方差字段 |
| legacy_gps_status | false | true 恢复原 GPS status/service 和协方差排列 |
| orientation_enu | false | true 时车体模式 yaw=90°−raw yaw，假设原始姿态为 NED/FRD |
| use_gps_time | false | 默认主机 ROS 时钟，true 启用 GPS 时间 |
| gps_utc_leap_seconds | 18 | GPS 到 UTC 转换的闰秒数，可按设备实际调整 |
| frame_mode | auto | auto、58、63（字符串） |
| qos_depth | 100 | KeepLast 队列深度 |
| qos_reliable | true | 默认 reliable；false 为 best_effort |
| poll_interval_ms | 1 | 非阻塞串口轮询周期 |
| auto_idle_ms | 20 | auto 模式末尾 58 字节帧等待扩展的超时 |
| reconnect_ms | 1000 | 打开串口失败/断开后的重试间隔 |

固定帧模式可避免 58/63 字节自动判断的歧义。如果设备明确使用带 GPS 周的 63 字节协议，建议：

```bash
ros2 launch ins demo.launch.py port:=/dev/imu baudrate:=230400 frame_mode:=63
```

若为纯 58 字节，使用 `frame_mode:=58`。auto 兼容两者：验证 base XOR，再检查扩展 XOR，优先识别紧邻的下一帧头。扩展损坏但 base XOR 正常时，auto 可能按 58 字节处理；严格 63 模式则拒绝。auto 在低速或异常分段时有 20 ms 等待窗口；若帧格式已知，使用固定模式。没有改动原协议的字段比例和字节偏移：帧头 BD DB 0B，base XOR byte 57，GPS 周 byte 58..61，扩展 XOR byte 62。若设备固件输出其他协议，需要厂商协议文档和原始二进制采样验证。

## 5. LIO-SAM / 坐标与时间

原驱动使用 [x, -y, -z] 处理加速度和角速度；姿态沿用 (roll, -pitch, -yaw) 的欧拉角符号映射。该默认值是兼容原代码，而不是声明设备姿态一定已经是标准 ENU。若厂商确认原始姿态为 NED/FRD（航向从北顺时针），可尝试 `orientation_enu:=true`，但必须实际核对东、北方向和转向；不得仅凭静态重力判断航向。

车辆静止水平且安装方向与原版相同：z 加速度应约 +9.8 m/s²，x/y 约为零，角速度接近零，四元数范数约 1。若安装不同，修改坐标变换或正确配置外参，不要仅修改 frame_id 来替代实际 TF。驱动不广播 TF；LIO-SAM 中配置的 IMU-LiDAR 外参需对应这里实际发布的坐标，避免重复转换。

原 ROS 1 launch 虽把 use_gps_time 设为 true，但源码实际始终使用 ros::Time::now()；本版默认 false，延续实际行为。设置 true 后才执行 GPS 周/周内秒到 UTC 的转换。周未知、周内秒非法、超出 ROS 2 时间范围或使用仿真时钟时采用 ROS 当前时钟。若 GPS 周只来自早期扩展帧，后续 58 字节帧会沿用最后已知周；跨周或设备时钟异常时应使用完整 63 字节帧并核对时间。启用 GPS 时间前，确认 IMU 和 LiDAR 使用同一时间基准。主机时间是解析/发布时刻，串口批量到达会产生时间抖动；对高精度融合，优先经过验证的硬件时间同步。

原 IMU 将无协方差的有效测量标记为 -1，本版改为全零（未知协方差），保留实际测量；有姿态标准差时按 rad² 填对角线。GPS 默认把原 position_type=0 映射为 NO_FIX、其他值映射为 FIX（不猜测 RTK 类型），service=0 表示未提供星座位掩码，卫星数在自定义消息 numsv。GPS 协方差按 ENU 排列（假设原标准差为米，待厂商确认），无标准差时为全零/UNKNOWN。旧非标准字段可通过 legacy_gps_status 和旧协方差选项恢复。

## 6. 频率和故障排查

每 5 秒日志显示实际 RX B/s、通过校验的帧频率、累计有效帧数、校验错误与丢弃字节。不要用 1 ms 定时器频率或单纯的头字节出现次数当作真实帧率。230400 baud / 8N1 的理论上限为 23040 B/s（约 365 个 63 字节帧/s）；实际频率由设备配置、传输及协议决定。

- 串口打不开：核对路径、权限、其他进程占用，节点自动重连。
- 有字节但无有效帧：核对波特率、协议、固定帧模式，保存原始数据供排查。
- 有话题但无数据：`ros2 topic info /imu_raw -v` 检查 QoS，默认 reliable 可匹配 reliable/best_effort 订阅者。若设置 best_effort，订阅端也要兼容。
- 不要在节点运行时另外打开同一个串口抓包。

## 7. 测试与验证边界

```bash
cd ~/ros2_ws
colcon test --packages-select ins --event-handlers console_direct+
colcon test-result --verbose
# 无 ROS 时独立运行协议/串口测试（在 ins 包目录）
g++ -std=c++17 -Wall -Wextra -Wpedantic -pthread -Iinclude test/protocol_test.cpp -o /tmp/ins_protocol_test
/tmp/ins_protocol_test
```

交付前已实际在 Linux 上用 g++ 编译运行协议/串口独立测试：字段比例、58/63 字节帧、混合帧、拆包粘包、所有 63 字节切分点、XOR 错误恢复、空闲尾帧、重置状态、伪终端串口收发及断开均通过。launch Python 语法、package.xml XML、YAML 解析通过。当前交付环境没有安装 ROS 2 Humble，也没有真实 IMU，未执行完整 colcon 编译或硬件联调；请在目标机上执行上面的命令。原包许可证为 TODO，沿用原声明，重新发布前应向原作者确认授权。

参考：ROS 2 Humble 同包自定义消息：https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Single-Package-Define-And-Use-Interface.html
