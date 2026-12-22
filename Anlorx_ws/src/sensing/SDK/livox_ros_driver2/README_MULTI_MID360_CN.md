# ROS 2 多台 Livox MID-360 驱动（独立 Frame、话题和点云过滤）

基于用户提供的 livox_ros_driver2 工程修改，保留原 ROS 2 编译入口及旧 launch 的行为。新增多雷达 launch；不需要启动多个 SDK 进程，也不需要额外的 Python 点云过滤节点。

## 1. 工程文件

| 文件 | 用途 |
|---|---|
| `config/MID360_multi_config.json` | SDK 网络配置、雷达 IP 列表 |
| `config/MID360_multi_output.json` | 每台雷达独立的 frame、ROS 话题、过滤范围 |
| `launch_ROS2/msg_MID360_multi_launch.py` | 一个 ROS 2 节点启动多台 MID-360 |
| `src/parse_cfg_file/multi_lidar_output.h` | 配置读取、校验、点云过滤 C++ 实现 |
| `src/lddc.h`、`src/lddc.cpp` | 按设备 IP 创建发布器，每台雷达只输出一个点云话题和一个 IMU 话题 |
| `src/livox_ros_driver2.cpp` | 新参数和启动初始化 |
| `tests/` | 不依赖 ROS/SDK 的 C++ 配置和过滤单元测试 |

## 2. 配置网络

沿用上传工程的主机 IP `192.168.86.10` 和已有雷达 IP `192.168.86.201`，第二台 `192.168.86.202` 为示例，请替换成真实设备 IP。

两台雷达接入同一可达网络（例如交换机），主机网卡使用正确 IP 和掩码（此示例可设为 `192.168.86.10/24`），设备 IP 必须唯一。保留 SDK 原有的端口设置；一个驱动节点接收所有雷达数据。不要另外同时启动旧版 launch 争用端口。

`MID360_multi_config.json` 中 `lidar_configs` 每个元素配置一台雷达；增加第三台时复制一条并改 IP，同时在 `MID360_multi_output.json` 的 `lidars` 增加对应条目。两份 JSON 的 IP 集合必须完全一致，顺序不限；以 SDK 的 IP handle 匹配，不使用发现顺序。当前原驱动 `kMaxSourceLidar` 为 32（仅是软件上限，实际带宽和 CPU 负载取决于设备数量）。

本模式要求 SDK 的 `extrinsic_parameter` 六项为 0，避免本地 frame 与点云坐标定义冲突。真实安装外参通过 URDF 或 TF 表达；不要把雷达实际安装角误填到过滤角度。原始单雷达 launch 不受此新校验约束。

## 3. 配置输出和过滤

`MID360_multi_output.json` 单台雷达示例：

```json
{
  "ip": "192.168.86.201",
  "frame_id": "lidar_front_link",
  "imu_frame_id": "lidar_front_link",
  "point_topic": "/lidar/front/points",
  "imu_topic": "/lidar/front/imu",
  "filter": {
    "enabled": true,
    "range_min": 0.3,
    "range_max": 40.0,
    "azimuth_min": -90.0,
    "azimuth_max": 90.0,
    "azimuth_mode": "keep",
    "elevation_min": -90.0,
    "elevation_max": 90.0
  }
}
```

必须填写 `ip`、`frame_id`、`point_topic`、`imu_topic`；`imu_frame_id` 默认同 `frame_id`。每台雷达只创建一个点云发布器，点云始终发布到 `point_topic`：`filter.enabled: true` 时只发布过滤后的点云；过滤未启用时只发布原始点云，不会额外发布第二份点云。每台雷达另有独立的 IMU 话题 `imu_topic`。旧配置中的 `raw_topic` 字段不再使用。每台设备之间 frame 不可重复，话题均需是唯一绝对名称（以 `/` 起始）；同一台设备可以让点云与 IMU 使用同一 frame。设置 frame 名仅改变消息头，不旋转坐标或发布 TF，也不进行 IMU 坐标变换。

过滤默认关闭（无 `filter` 或 `enabled: false`）；开启后，默认范围 0~200 m，方位角 -180~180°，俯仰角 -90~90°，保留范围内的点。过滤发生在驱动解码并转换为米制坐标之后、ROS 消息封装之前，过滤后的结果直接发布到唯一的 `point_topic`。

- 距离 `r = sqrt(x*x+y*y+z*z)`，单位 m，含上下边界；开启过滤时会删除 NaN/Inf 和 (0,0,0) 无效点。
- 水平方位角 `atan2(y,x)`，单位度，+X 为 0°、+Y 为 90°、-X 为 ±180°、-Y 为 -90°。
- 角度从 `azimuth_min` 逆时针到 `azimuth_max`，含边界；支持跨 ±180° 或 0/360°，绝对跨度至少 360° 表示全圆；上下限相同表示单一方向，不表示全圆。
- `azimuth_mode: keep` 保留指定扇区；`exclude` 剔除指定扇区，其他距离/俯仰条件继续生效。
- 俯仰角 `atan2(z, sqrt(x*x+y*y))`，单位度，范围 [-90,90]。
- 两种消息格式都保留原始点顺序、intensity/reflectivity、tag、line 和每点时间戳；不重置时间基准。过滤后正确更新 width、row_step、data 大小或 point_num。全帧被滤除时发布空消息，保留原帧时间。
- 过滤规则启动时读取，修改配置后重启节点，不支持运行中热更新。

常用方位配置（均是每台雷达自己的局部坐标系）：

| 需求 | azimuth_min | azimuth_max | azimuth_mode |
|---|---:|---:|---|
| 360° 全保留 | -180 | 180 | keep |
| +X 前半圈 | -90 | 90 | keep |
| -X 后半圈 | 90 | -90 | keep |
| +Y 左半圈 | 0 | 180 | keep |
| -Y 右半圈 | -180 | 0 | keep |
| 屏蔽后方 60° | 150 | -150 | exclude |
| 跨零度窄扇区 | 350 | 10 | keep |

默认例子 front 保留其本地 +X 半圈、0.3–40 m；rear 保留其本地 -X 半圈、0.3–30 m。这只是演示参数；如果后雷达物理旋转 180°，通常其车后方向反而对应自身 +X，必须按安装方向调整。

## 4. 编译（以 ROS 2 Humble 为例）

先按原工程要求安装 Livox-SDK2、ROS 2、PCL 等依赖。将压缩包中的 `livox_ros_driver2/` 替换工作空间中原包（原包备份到工作空间外，避免 colcon 发现重名包）。原工程已有 `package.xml`、`build.sh` 和 CMake ROS 2 修复，本次保留。

```bash
source /opt/ros/humble/setup.bash
cd ~/Anlorx_work2/Anlorx_ws  # 原 README 所示工作空间；按你的实际路径调整
colcon build --symlink-install --packages-select livox_ros_driver2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
source install/setup.bash
```

如果原工程用 `./make.sh livox_ros_driver2`，也可继续使用原命令。若遇到旧 CMake 缓存错误，备份后只清理该包的 `build/livox_ros_driver2` 并重新编译，通常不需要删除其他包。

## 5. 启动

```bash
# 默认 PointCloud2，10 Hz（所有雷达共用发布频率）
ros2 launch livox_ros_driver2 msg_MID360_multi_launch.py

# Livox CustomMsg，适用于需要该格式的算法
ros2 launch livox_ros_driver2 msg_MID360_multi_launch.py xfer_format:=1

# 使用自定义配置及频率（换成实际绝对路径）
ros2 launch livox_ros_driver2 msg_MID360_multi_launch.py \
  user_config_path:=/absolute/path/MID360_multi_config.json \
  lidar_output_config_path:=/absolute/path/MID360_multi_output.json \
  publish_freq:=20.0
```

旧 `msg_MID360_launch.py` 仍保持原行为（原始单台配置、默认共享话题和全局 frame）。使用新功能务必启动 `msg_MID360_multi_launch.py`，或显式传 `multi_topic=1` 与非空 `lidar_output_config_path`，同时 `data_src=0`、`output_data_type=0`、`xfer_format=0/1`。

## 6. 检查

实车融合入口默认使用 `realtime_pointcloud:=true`。在独立启动多雷达驱动时也可传入该选项，它适用于已配置分路输出的在线 PointCloud2。每台雷达根据主机收包时间独立组帧，窗口边界对齐到同一系统时钟，消息时间戳取窗口起点，待发点云只保留最新一帧。单调时钟用于判断原始包是否排队过久。点云订阅端需要 Best Effort QoS。选择这一模式时，Livox IMU 也使用主机接收时间。未开启时保持已有的设备时间选择和默认 DDS QoS。

```bash
ros2 topic list
ros2 topic hz /lidar/front/points
ros2 topic hz /lidar/rear/points
ros2 topic echo /lidar/front/points --once --field header
ros2 topic echo /lidar/rear/points --once --field header
# 对比过滤前后的点数（PointCloud2 模式）
ros2 topic echo /lidar/front/points --once --field width
```

在 RViz2 中为两台雷达分别添加 PointCloud2 display；如果使用 `xfer_format=1`，RViz2 标准 PointCloud2 display 不会直接显示 Livox CustomMsg。若启用多个 frame，需要通过 TF 连接到共同的 `base_link` 或其他固定坐标系。以下只是演示零外参的测试方法（实际必须用标定值，已有 TF 时不要重复发布）：

```bash
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 \
  --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id lidar_front_link
# 另一个终端
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 \
  --roll 0 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id lidar_rear_link
```

默认沿用原驱动的 ROS 2 publisher QoS（reliable）；每台雷达仅构造并发布一份点云消息，不再额外构造或发送未过滤点云副本。每台雷达仍需实际连接并有数据才会发布；预建话题出现不意味着硬件已在线。

## 7. 测试与限制

```bash
bash tests/run_multi_lidar_tests.sh
```

交付前已在 C++17 环境实际运行该测试，覆盖两台设备 IP 匹配、扇区/跨界/全圆、距离与俯仰、排除模式、无效点、全部过滤、时间戳及字段保留，以及错误配置拒绝。两个 JSON 和新增 Python launch 已进行语法检查。

交付环境没有 ROS 2、Livox-SDK2 和实际雷达，尚未执行整个驱动的 colcon 编译、真实设备联调、RViz 显示或吞吐测试；不声称上述端到端验证已完成。原驱动数据接收与消息结构保留，新增逻辑在实际设备上仍需验证。
