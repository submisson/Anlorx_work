# anlorx_control_msgs

Anlorx 四舵轮独立转向、独立驱动底盘的 ROS 2 消息接口包。用于正常导航、蟹行、横移、旋转和侧叉托盘作业的底盘运动控制。仅定义接口，不包含运动学、控制算法、驱动程序或安全逻辑。

## 1. 消息清单

| 消息 | 作用 |
| --- | --- |
| `ChassisCommand` | 车身三自由度目标速度与可选速度变化率（原始消息保留） |
| `WheelCommand` | 单轮目标转角和驱动角速度（原始消息保留） |
| `FourWheelCommand` | 四个独立车轮的执行目标（原始消息保留） |
| `WheelStatus` | 单轮实测转角、轮速、有效性、就绪与故障信息 |
| `FourWheelStatus` | 同一参考时刻的四轮反馈 |
| `ChassisStatus` | 可选的车身实测速度、协方差、静止及制动反馈 |
| `ChassisMotionLimits` | 动态方向速度上限和正常加速度上限 |
| `ChassisControlStatus` | 指令仲裁状态、来源、超时、互锁与故障 |

上传的三个原始 `.msg` 文件逐字节保留（包括注释和字段顺序）。其余五个类型是独立新增的消息，不改变现有消息的布局。货叉伸缩、举升、载荷检测以及取卸货任务应放在单独的 `anlorx_cargo_msgs`，而不是混入车身速度指令。

## 2. 推荐的数据流

```text
Autoware Trajectory (normal navigation / pallet docking)
                       |
              Holonomic Controller
                       | ChassisCommand
              Chassis Command Gate <--- ChassisMotionLimits
                       | ChassisCommand
              Four Wheel Kinematics
                       | FourWheelCommand
              Vehicle Interface / drive and steering actuators
                       | FourWheelStatus
              Forward Kinematics
                       | ChassisStatus (optional)
                       +--> Autoware VelocityReport / wheel odometry

Chassis Command Gate --> ChassisControlStatus
Cargo Safety Supervisor --> ChassisMotionLimits
```

规划仍可使用 `autoware_planning_msgs/msg/Trajectory`；底盘实测速度可继续发布 `autoware_vehicle_msgs/msg/VelocityReport`，定位继续使用 `nav_msgs/msg/Odometry`。不要把新旧控制消息作为两个独立、同时有效的底盘控制源；应经过同一个仲裁器。保持消息类型并不意味着原有规划、EKF 或安全模块天然支持全向运动，仍需适配与验证。

## 3. 坐标系、单位和时间契约

- 采用 ROS REP-103：车身 +X 向前、+Y 向左、+Z 向上；绕 +Z 逆时针为正；SI 单位。
- 默认统一使用原 Autoware `base_link`（通常位于后轴中心），车身 Twist 指的是该参考点的速度。若控制器内部以 `base_center` 为参考点，必须进行刚体速度换算后再发布；不能只更改 `frame_id`。
- `ChassisCommand.twist.linear.x/y` 为纵向/横向速度（m/s），`angular.z` 为航向角速度（rad/s）；其余分量为零。
- `acceleration_valid=false` 表示 `acceleration` 不参与控制；为 true 时 `linear.x/y`、`angular.z` 表示车身坐标速度分量的时间导数（m/s²、rad/s²），并非直接等于 IMU 测量值。其余分量为零。
- `WheelCommand.steering_angle_rad` 为车轮滚动方向相对于车身 +X 的目标转角，逆时针为正；`drive_velocity_radps` 为车轮端的有符号角速度，正值沿该转角的正向滚动。角度不能擅自截断至 ±90°；具体允许范围、解缠绕策略及传动比由硬件模型确定。反馈使用相同符号约定。
- 四轮位置顺序固定为 `front_left`（FL）、`front_right`（FR）、`rear_left`（RL）、`rear_right`（RR），左右按车身朝前方向判断。
- 指令 `header.stamp` 是产生时刻，`control_time` 是计划生效时刻（零表示收到有效指令后尽快执行），`valid_until` 是绝对失效时刻；所有时钟必须处于同一 ROS 时间域。反馈 `header.stamp` 是实际测量时刻；四轮反馈须在配置的同步容差内，否则将不可靠的反馈标为无效。
- `valid_until` 必须非零、在当前时间之后，不得早于生效时间；还应限制最大指令寿命、未来时间偏差和接收端看门狗。过期、失序、非有限数值、错误坐标系、时钟跳变、数据缺失或无效反馈应触发控制器定义的安全停止策略。不能无限保持最后一个有效运动指令。
- `ChassisStatus.twist` 由实测反馈求解，不应复制目标指令。协方差为 6×6 行优先矩阵，顺序 vx、vy、vz、wx、wy、wz。`covariance_valid=false` 时不可作为已知协方差融合；未观测自由度不得被当作零方差的精确测量。若需要对接 `VelocityReport`，用同一实测估计生成标准消息，避免存在两个不一致的速度来源。

### 车身中心与后轴参考点的换算

若 C 相对于 B（`base_link`）的位置为 `(dx, dy)`，则：

```text
vx_C = vx_B - wz * dy
vy_C = vy_B + wz * dx
```

反向转换为 `vx_B = vx_C + wz * dy`、`vy_B = vy_C - wz * dx`。例如绕车身中心原地旋转时，若 `dx != 0`，后轴中心的横向速度一般不为零。

### 四舵轮逆运动学（理想低速、无侧滑）

对第 i 个车轮，其位置 `(xi, yi)` 必须相对于同一车身速度参考点定义：

```text
wheel_vx = vx - wz * yi
wheel_vy = vy + wz * xi
steering = atan2(wheel_vy, wheel_vx)
wheel_angular_velocity = hypot(wheel_vx, wheel_vy) / wheel_radius
```

可选等效解 `(steering + pi, -wheel_angular_velocity)`，须根据实际轮角、机械限位、转向速度、制动和驱动限制选取。零轮速时保持合理轮角。四轮约束不可通过无协调地独立裁剪而破坏运动一致性。该模型及本消息包不保证真实底盘的可执行性。

## 4. 建议话题（可通过 ROS 2 remap 调整）

| Topic | Type | 建议发布者 |
| --- | --- | --- |
| `/control/trajectory_follower/chassis_cmd` | `ChassisCommand` | 全向轨迹控制器 |
| `/control/command/chassis_cmd` | `ChassisCommand` | 底盘指令 Gate |
| `/vehicle/command/four_wheel_cmd` | `FourWheelCommand` | 四轮运动学解算器 |
| `/vehicle/status/four_wheel_status` | `FourWheelStatus` | 底盘驱动接口 |
| `/vehicle/status/chassis_status` | `ChassisStatus` | 正运动学与底盘状态汇总 |
| `/control/constraints/chassis_motion_limits` | `ChassisMotionLimits` | 限制汇总/货叉安全监督 |
| `/control/status/chassis_control_status` | `ChassisControlStatus` | 底盘指令 Gate |
| `/vehicle/status/velocity_status` | `autoware_vehicle_msgs/msg/VelocityReport` | 同一实测速度估计的兼容输出 |

新增接口的 QoS 建议：运动指令使用 VOLATILE、KEEP_LAST(1)，可靠性由控制链路时延要求和双方兼容性确定；反馈按传输链路与时延要求配置。所有周期性消息都需要接收端新鲜度检测，QoS 不能替代看门狗。

## 5. 正常导航与侧叉作业

`ChassisCommand` 不需要 `motion_mode` 来区分直行、横移和旋转，因为同一套 Twist 已经可以描述这些运动。业务状态由任务管理器维护。

| 作业状态 | 底盘 | 货叉 |
| --- | --- | --- |
| 空载/载货导航 | 跟踪导航轨迹；载货时应用验证过的动态限制 | 保持并确认运输位置 |
| 托盘对位 | 跟踪短距离全向轨迹 | 保持安全位置 |
| 横移插叉 | 按作业授权只执行经校验的运动 | 伸缩和举升保持 |
| 伸叉/举升/收叉 | 默认受控停车并确认保持 | 执行独立机构命令 |
| 故障/急停 | 安全停止三个自由度并保持制动 | 安全停止并保持载荷 |

`ChassisMotionLimits` 是方向限制的非负幅值，接收端使用：

```text
-max_reverse_velocity_mps <= vx <= max_forward_velocity_mps
-max_right_velocity_mps   <= vy <= max_left_velocity_mps
-max_cw_yaw_rate_radps     <= wz <= max_ccw_yaw_rate_radps
```

`motion_permitted=false` 表示禁止正常运动；任意一个方向的上限为零，表示禁止该方向。加速度字段描述正常指令整形的绝对速度变化率上限，不得阻碍安全制动。多源限制应汇总为最严格的有效限制；必要来源失效时不能默认解除限制。该消息只表达分量上限，不能替代轮速/轮角耦合约束、实际载重曲线、倾覆约束及动态碰撞检测。

`ChassisControlStatus` 与 Autoware 自身的驾驶模式、物流任务模式分离。`active_source` 表示实际仲裁来源，`motion_authorized` 表示允许正常动作；`stop_requested`、`emergency_stop_active`、`command_timeout`、`interlock_inhibit` 分别报告对应状态。软件状态不等同于硬件安全回路状态，不能以此单独解除急停。

## 6. 编译与使用

将本目录放入工作空间，例如 `~/Anlorx_work2/Anlorx_ws/src/common/anlorx_control_msgs`，不要保留同名包的第二份副本。确认 `package.xml` 中的维护者和许可证：原压缩包没有提供这些信息，目前为明确的占位值。

```bash
cd ~/Anlorx_work2/Anlorx_ws
# 以你的实际 ROS 2 发行版为准，例如 humble 或 jazzy
source /opt/ros/<your_ros_distro>/setup.bash
colcon build --packages-up-to anlorx_control_msgs --symlink-install
source install/setup.bash
ros2 interface show anlorx_control_msgs/msg/ChassisCommand
ros2 interface show anlorx_control_msgs/msg/FourWheelStatus
ros2 interface show anlorx_control_msgs/msg/ChassisMotionLimits
```

C++ 消费者的 `package.xml` 增加 `<depend>anlorx_control_msgs</depend>`，`CMakeLists.txt` 增加 `find_package(anlorx_control_msgs REQUIRED)` 并将它加入相应 target 的 `ament_target_dependencies`。

```cpp
#include <anlorx_control_msgs/msg/chassis_command.hpp>
#include <anlorx_control_msgs/msg/four_wheel_command.hpp>
#include <anlorx_control_msgs/msg/four_wheel_status.hpp>
#include <anlorx_control_msgs/msg/chassis_status.hpp>
#include <anlorx_control_msgs/msg/chassis_motion_limits.hpp>
#include <anlorx_control_msgs/msg/chassis_control_status.hpp>
```

Python 消费者：

```python
from anlorx_control_msgs.msg import ChassisCommand, FourWheelStatus
```

编译后可以运行离线类型支持测试（需要 `rclpy`，不发布任何话题、不连接底盘）：

```bash
python3 src/common/anlorx_control_msgs/test/smoke_test.py
```

当前交付环境无 ROS 2/ament/colcon，只进行了静态检查，尚未执行真实 ROS 2 编译、序列化测试、仿真或实车验证。测试脚本需在你的工作空间构建并 source 后运行。

## 7. 安全边界

- 所有新增状态和限制都要求有效性及超时判断。默认零数值、`healthy=false`、`motion_permitted=false` 或未知状态绝不能被解释为可运动或静止确认。
- `ChassisCommand` 与 `FourWheelCommand` 保持原始布局，没有急停或使能字段；执行许可由独立仲裁器、安全回路与底盘驱动共同管理。零速度目标不是机械制动或安全停车的证明。
- 货叉伸出时的速度、载荷、倾覆风险和实际扫掠轮廓必须由机构/安全模块校验；本包不提供经认证的安全功能。
- 需要修改现有控制器、Gate、Vehicle Interface、定位模型及相关安全监控的实际实现，不能仅替换消息包就进行实车作业。

## 8. 参考

- ROS 2 自定义接口教程：<https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Custom-ROS2-Interfaces.html>
- ROS REP-103：<https://www.ros.org/reps/rep-0103.html>
- Autoware `TrajectoryPoint`：<https://github.com/autowarefoundation/autoware_msgs/blob/main/autoware_planning_msgs/msg/TrajectoryPoint.msg>
- Autoware `VelocityReport`：<https://github.com/autowarefoundation/autoware_msgs/blob/main/autoware_vehicle_msgs/msg/VelocityReport.msg>




anlorx_control_msgs/
├── CMakeLists.txt
├── package.xml
├── README.md
│
├── msg/
│   ├── ChassisCommand.msg          # 车身运动控制
│   ├── WheelCommand.msg            # 单轮控制指令
│   ├── FourWheelCommand.msg        # 四轮控制指令
│   │
│   ├── WheelStatus.msg             # 单轮状态反馈
│   ├── FourWheelStatus.msg         # 四轮状态反馈
│   ├── ChassisStatus.msg           # 底盘运动状态
│   ├── ChassisMotionLimits.msg     # 动态运动限制
│   └── ChassisControlStatus.msg    # 控制仲裁状态
│
└── test/
    └── smoke_test.py               # 消息序列化测试