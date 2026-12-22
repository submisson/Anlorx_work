# 三层大型商场施工场景 — ROS 2 Humble / Gazebo Classic 11

本包基于用户上传 `gazebo_sim.zip` 中 `four_ws_gazebo` 的物理 URDF、`four_ws_vehicle_description` 的原始 DAE 网格及 `four_ws_sensor_kit_description` / `four_ws_sensor_kit_launch` 的标定、裁剪配置。保留原车碰撞体、惯量、车轮/转向关节、IMU 和五路 MID-360 模拟扫描实现。独立版新增标准 Twist 转四轮速度/转角的 Gazebo 插件，不依赖原工程未附带的 `anlorx_control_msgs`、`anlorx_vehicle_msgs`。`backend:=original` 可接原工程（须由用户已有工作区提供原始包和其依赖），不修改原始项目。

## 1. 设计参数（单位 m）

按 1:1 实际尺寸建模。将用户给出的 3 × 1.4 × 1.75 m 作为车辆参考包络，不把原 CAD 缩放。原 `vehicle_info.param.yaml` 的长度约 2.68 m、宽约 1.339 m、高 1.915 m；原自车点云裁剪框宽约 1.379 m。电梯按较大包络留安全余量，并非 3 × 1.4 × 1.75 m 的小轿厢。若用户给的是电梯尺寸，其 1.75 m 高度不足以容纳原车模型，需重新确认。

| 项目 | 数值 |
|---|---|
| 施工区域范围 | x=-32..72，y=-30..30（104 × 60） |
| 商场主体 | x=0..48，y=-16..16（48 × 32） |
| 楼层 | 1F z=0；2F z=4.5；3F z=9 |
| 屋面 | z=13.5，局部未封顶（不是第四层可行驶楼层） |
| 中庭 | x=15..29、y=-6..6；二三层真实挑空、有护栏 |
| 室内路线 | 1F y=0 中轴；2F/3F 两侧 y=±10 左右环线 |
| 店铺 | 每层南北两侧，店铺入口 4.4 m |
| 西侧主入口 | x=0，y=-3..3（6 m） |
| 电梯 | 轿厢平台 5 × 3.6 m；中心 x=50.53, y=0 |
| 轿厢有效停放区 | 约 4.45 × 3.16 m（互锁校验区域），顶部净高约 3.67 m |
| 电梯层站门 / 轿门 | 垂直滑动式；升起后下缘约 2.4 m |
| 电梯行程 | 0..9 m，最大目标速度 0.65 m/s，目标加速度限幅 0.45 m/s² |
| 初始车辆位置 | x=-14，y=0，z=0.205，yaw=0，位于商场西侧路面 |

场地示意（非比例图）：

```text
                            北 +y
   围挡 ┌───────────────────────────────────────────────────┐
        │   材料堆场       北侧脚手架            塔吊       │
        │               ┌─────────────────────────────┐     │
        │               │ 店铺/隔墙/材料  北侧店铺     │     │
        │               │  ← 北侧通道 y≈10 →          │     │
 西门   │ 路面 车→ 入口 │ 西厅  [中央挑空]   东厅     ├─┐   │
 x=-30  │    x=-14      │ x0    x15..29      x48      │梯│   │
        │               │  ← 南侧通道 y≈-10 →         ├─┘   │
        │               │ 店铺/隔墙/材料  南侧店铺     │     │
        │               └─────────────────────────────┘     │
        │  集装箱/办公室        脚手架、挖掘机、管材          │
        └───────────────────────────────────────────────────┘
                         南 -y              +x 东
```

二、三层的路线须避开中庭：从电梯驶出到 x≈40，在东厅转向到 y≈10 或 -10，经环形通道驶向西厅 x≈10，再返回。1F 中轴可以直通施工电梯。室外有围挡、锥桶、物料、集装箱、办公室、脚手架、塔吊、挖掘机，室内有混凝土结构、砖墙、店铺隔断、管线、工作灯及材料。机械道具是静态的，不提供塔吊/挖掘机动作控制。

## 2. 安装与编译（独立版，推荐先运行）

目标环境 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11。不是 Gazebo Fortress / Harmonic。已安装 ROS Humble 的终端执行：

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-robot-state-publisher \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-yaml python3-pil
mkdir -p ~/mall_ws/src
# 将下载的 mall_construction_ros2_humble.zip 放到当前目录
unzip mall_construction_ros2_humble.zip -d ~/mall_ws/src
cd ~/mall_ws
# 如从未初始化 rosdep，先执行 sudo rosdep init（仅第一次）
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --symlink-install --packages-select mall_construction
source install/setup.bash
ros2 launch mall_construction mall.launch.py
```

不要把完整旧 Autoware 源码一起放入独立工作区后直接 `colcon build` 全部；旧包需要额外的项目依赖。独立版只需本包和上面标准 ROS/Gazebo 依赖。Gazebo Classic 11 已于 2025 年停止维护；保留 Classic 是为兼容上传工程现有插件。

如果画面较慢，降低每雷达每帧采样数，或关闭 GUI：

```bash
ros2 launch mall_construction mall.launch.py points_per_frame:=600
ros2 launch mall_construction mall.launch.py gui:=false points_per_frame:=600
```

原始雷达实现为 ODE 碰撞射线合成（并非真实 MID-360 固件或完整光学模型），默认每头每帧 1200 点，可指定原项目的 `pattern_csv:=/absolute/path.csv`。细部视觉装饰并非都建有独立碰撞体；对扫描或导航有意义的主要结构、障碍物和电梯具有碰撞体。材质纹理本地生成，不依赖联网模型库。

## 3. 车辆控制（默认 standalone）

在另一个终端：

```bash
source /opt/ros/humble/setup.bash
source ~/mall_ws/install/setup.bash
ros2 run mall_construction teleop.py --speed 0.5
```

按住/重复 W 前进，S 后退，A/D 横移左/右，Q/E 原地旋转，空格停止，1/2/3 呼梯，X 退出。松开键会停止；转向到位前禁止车轮驱动。若呼梯被阻止，先停稳再重新按楼层键。也可用标准话题：

```bash
# 直行（Ctrl+C 停止发布，0.35 仿真秒超时后自动制动）
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.6}}'
# 横移
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {y: 0.3}}'
# 原地转向
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{angular: {z: 0.35}}'
# 停车；不要与 teleop 同时发送指令
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

从 x=-14 驶入 x=0 的西入口，沿 y=0 一直行驶至 x≈50.53；在轿厢中心停车。慢速过门槛，建议速度 ≤0.3 m/s；使用 x:=43 可在电梯前快速开始。电梯从 1F 开门状态启动（需要几秒）。不要在电梯运动过程中发布车辆移动指令。

## 4. 电梯控制与 ROS 话题

电梯采用一个平台 z 向 prismatic joint、三个层站门 prismatic joint、一个轿门 prismatic joint；ODE 速度马达实现限速/加速度和定位反馈，不 teleport 车辆、不焊接车与平台。车辆受重力和平台接触力带动。状态流程 OPENING → IDLE → CLOSING → MOVING → OPENING → IDLE。只有所有门关闭才允许移动，只有到站且速度足够低才开门。车辆处于门口跨界或在轿厢内未停稳时拒绝或撤销关门；这是针对名为 `four_ws` 车辆的保守包络仿真互锁，不是经过安全认证的真实电梯控制系统，不检测任意其他模型、人员，也不替代车辆控制指令联锁。

```bash
# 等待 IDLE floor=1 后发出指令
ros2 topic echo /mall/lift/status
# 另一个终端中呼叫 2F 或 3F（1、2、3 是有效层号）
ros2 topic pub --once /mall/lift/target_floor std_msgs/msg/Int32 '{data: 2}'
ros2 topic pub --once /mall/lift/target_floor std_msgs/msg/Int32 '{data: 3}'
ros2 topic pub --once /mall/lift/target_floor std_msgs/msg/Int32 '{data: 1}'
```

每次只发送一个命令，等待目标层的 `IDLE` 后再发下一个。忙碌时收到新楼层命令会拒绝，不会排队；楼层 0 表示移动中。

| 话题 | 类型 | 作用 |
|---|---|---|
| `/cmd_vel` | geometry_msgs/msg/Twist | 独立版四轮转向速度输入，FLU 坐标 |
| `/joint_states` | sensor_msgs/msg/JointState | 原八个转向/车轮关节状态 |
| `/sensing/lidar/l1/pointcloud_before_sync` 到 l5 | sensor_msgs/msg/PointCloud2 | 原五路扫描 |
| `/sensing/lidar/concatenated/pointcloud` | sensor_msgs/msg/PointCloud2 | 车体坐标下合并点云 |
| `/sensing/imu/imu_data` | sensor_msgs/msg/Imu | 原 IMU 插件输出 |
| `/sensing/vehicle_velocity_converter/twist_with_covariance` | geometry_msgs/msg/TwistWithCovarianceStamped | 车体测得速度 |
| `/mall/lift/target_floor` | std_msgs/msg/Int32 | 目标楼层 |
| `/mall/lift/current_floor` | std_msgs/msg/Int32 | 当前楼层（移动中 0） |
| `/mall/lift/height` | std_msgs/msg/Float64 | 平台高程 m |
| `/mall/lift/status` | std_msgs/msg/String | 状态、楼层、目标和拒绝原因 |
| `/gazebo/model_states` | gazebo_msgs/msg/ModelStates | Gazebo 世界模型真值 |
| `/tf`, `/tf_static`, `/clock` | 标准 ROS 消息 | 关节和传感器 TF、仿真时间 |

在 RViz2 中可将 Fixed Frame 设为 `base_link`，添加 RobotModel（`/robot_description`）和 PointCloud2（合并点云，QoS Best Effort）查看传感器结果。没有新增 SLAM、`map->odom` 或规划器；世界真值不等于定位 TF。

## 5. 接入原 Autoware 工程

把本包复制到现有工程工作区 `src/mall_construction`，确保原 `four_ws_gazebo` 已成功编译（包括原自定义消息包）。编译本包并 source 之后：

```bash
ros2 launch mall_construction mall.launch.py backend:=original
```

这会调用上传项目的 `four_ws_gazebo/launch/simulation.launch.py`，只替换 world 和初始位置，并设置本包插件/材质路径。车辆仍使用原 `/vehicle/command/four_wheel_cmd` 和 `/vehicle/status/four_wheel_status` 接口。不要对 original 后端使用本包 Twist teleop；可使用原 `drive_demo.py`，或者原 Autoware 接口。原工程的 PCD、Lanelet2 地图对应旧 yard，不能直接用于新三层商场，本包不提供 Autoware 可直接使用的新地图和多楼层规划器。

## 6. 验收

本交付环境已执行以下无 ROS 静态检查：

```bash
cd ~/mall_ws/src/mall_construction
python3 test/static_check.py
```

检查：Python AST、XML、名称唯一、物理几何正尺寸、楼板高程及中庭空洞、井道底部留空、五个电梯关节、原车 CAD 资源路径、五路雷达配置、世界生成一致性。输出 PASS 代表静态检查，不代表 Gazebo C++ 编译或运行成功。

在实际 ROS Humble/Gazebo 11 主机上执行：

```bash
# 可选：用 Gazebo 自带的 SDF 校验工具（已 source）
gz sdf -k ~/mall_ws/src/mall_construction/worlds/mall.world

# 验收 1：空载，从默认启动位置，另开终端执行
ros2 run mall_construction lift_check.py

# 验收 2：先关闭前一个仿真，再直接在轿厢中心启动
ros2 launch mall_construction mall.launch.py x:=50.53 y:=0 z:=0.205
# 另开终端（不要运行 teleop 或其他车辆命令源）
ros2 run mall_construction lift_check.py --loaded
```

验收脚本从 1F 依次至 2F、3F、1F；检查目标楼层、平台高程、车辆 z 随平台变化以及水平漂移。`--timeout` 为每一步的墙钟秒数，可按性能调大。验收失败会显示最后电梯状态，不会伪造通过。进一步检查：从西入口驶入、经过真实碰撞门槛、停车呼梯、到站驶出、沿环线返回、用横跨门口的车辆尝试呼梯并确认拒绝。上述 C++ 构建、GUI、物理载车和 ROS 话题验收尚未在交付环境实际执行（缺少 ROS/Gazebo）。

## 7. 修改与重新生成

```bash
cd ~/mall_ws/src/mall_construction
python3 tools/make_mall.py
python3 tools/make_textures.py
python3 test/static_check.py
cd ~/mall_ws
colcon build --symlink-install --packages-select mall_construction
source install/setup.bash
```

`tools/make_mall.py` 是参数化的场景源文件，`worlds/mall.world` 是已生成的完整 SDF，可直接使用。修改楼层高程时需同步修改 `FLOORS`、所有楼层相关几何和 `src/lift.cpp` 中的 `spacing_`、行程、验收脚本；改变电梯宽度/位置时同步修改电梯几何、滑动关节和 `safe_to_close()` 的互锁坐标。改电梯模型时必须确保所有动态几何不与井架相交。不要只改 C++ 行程或只改楼层 z。

主要文件：

```text
mall_construction/
├── CMakeLists.txt, package.xml, README.md
├── launch/mall.launch.py
├── worlds/mall.world
├── tools/make_mall.py, make_textures.py
├── models/mall_site_assets/         # 本地纹理和 OGRE 材质
├── urdf/four_ws.urdf, mesh/         # 上传原车资源
├── config/                         # 原标定、尺寸、裁剪等
├── mall_construction/model.py       # 原模型配置函数
├── src/twist_drive.cpp              # 新标准 Twist 四轮物理控制
├── src/lift.cpp                     # 电梯和门控状态机
├── src/mid360.cpp, pattern.hpp      # 上传原雷达扫描实现
├── scripts/teleop.py, lift_check.py
└── test/static_check.py
```

参考：Gazebo Classic ODE 关节速度马达（https://classic.gazebosim.org/tutorials?branch=set_velocity&tut=set_velocity）；Gazebo ROS packages Humble（https://index.ros.org/p/gazebo_msgs/）。
