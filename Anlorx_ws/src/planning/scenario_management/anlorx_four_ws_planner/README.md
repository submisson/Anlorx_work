# four_ws 自由区域、混合路线和右侧货叉

## 场景与指令归属

| 任务 | 规划和执行 |
| --- | --- |
| 路网内的普通目标 | 沿用 Lanelet 路由、道路避障、速度规划和原生轨迹校验。以车道切向接近目标 XY，停稳后校正最终航向。 |
| 停车场或车位 | 普通导航起点、途经点或终点涉及已标注的停车区时，优先保留原场景切换和泊车规划。执行器仍使用四轮分解。 |
| 路外目标、路外途经点、无路网 | 收到全局栅格后使用 Hybrid A*。混合任务依次加入可获得的 Lanelet 路由中心线引导点，整段用 MPPI 跟踪。 |
| 显式取货或卸货 | 空闲时接收任务。Hybrid A* 到侧向准备位，扫掠检查横移通道，低速跟踪并按阶段控制货叉。作业中局部栅格只负责防碰停车，不做绕行。 |

普通任务用 `/planning/set_waypoint_route`，清除任务用 `/planning/clear_route`。等待 `/planning/route_state` 为 UNSET 后再发下一单。取卸货使用独立请求话题。不要直接向 `active_task` 或控制话题下发业务请求。所有任务均由 mission planner 仲裁，使用 UUID 和时间戳作区分。清除任务、重新派单或全局地图变化后，过期的异步搜索结果不能接管。

four_ws 模式下，原生轨迹送入 `/planning/anlorx/native_trajectory`，只有本节点向 `/planning/trajectory` 发布。场景选择器在自由导航、取货、卸货时分别报告 `anlorx_grid`、`anlorx_pick`、`anlorx_drop`。轨迹跟踪节点核对场景、任务、路线、模式和反馈，再经控制门和四轮适配器下发。路外轨迹不构造虚拟 Lanelet 段，依赖 LaneletRoute 的显示和交通规则模块不能据此获得路外通行权。混合路线的道路段使用中心线引导和栅格避障，不执行完整的原生道路行为规划。应在允许自由通行的封闭区域使用，并把禁行区写入全局地图。

混合任务在出发前完成连接，不在路网边界切换控制器或插入停车点。没有可用路网引导时用栅格搜索。遇到换向、障碍、反馈超时或无可行路径时仍会停车。起终点都在路网内时，普通任务优先原生规划。如要经过路外区域，在请求的 `waypoints` 中提供路外途经点。

## 构建与启动

本次接口有破坏性变更。控制类型为 `anlorx_control_msgs/msg/AnlorxControl`，轮端接口为 `AnlorxFourWheelCommand` 和 `AnlorxFourWheelStatus`，子消息也使用 Anlorx 前缀。重新构建工作区和外部驱动，更新桥接配置。下列命令在有 ROS 2 和 Autoware 依赖的工作区根目录运行。

```bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select anlorx_four_ws_planner anlorx_four_wheel_control_adapter autoware_trajectory_follower_node
colcon test-result --verbose
```

有路网和全局栅格的 Gazebo 示例需要另备与地图坐标一致的 YAML 及图像文件。

```bash
ros2 launch autoware_launch gazebo_4ws.launch.xml with_autoware:=true \
  launch_grid_map:=true grid_map_path:=/maps/yard/grid_map.yaml
```

常规 `autoware.launch.xml` 使用 `vehicle_model:=four_ws_vehicle`，同样支持 `launch_grid_map`、`grid_map_path` 和 `four_ws_planner_config`。已有全局代价地图发布者时保持 `launch_grid_map:=false`。不要重复启动规划器。

无 Lanelet、无 PCD 的独立入口可直接接外部定位和局部栅格。若外部已经发布全局代价地图，省略 `grid_map_path`。若只需要规划，设置 `launch_control:=false`。

```bash
ros2 launch autoware_launch four_ws_grid.launch.xml \
  grid_map_path:=/maps/yard/grid_map.yaml launch_control:=false
```

此入口默认启动标准控制组件，关闭依赖 Lanelet 的车道偏离检查。它不启动定位、局部感知、系统状态、车辆驱动或自动驾驶授权。单独接实车时，可用 `launch_wheel_adapter:=true` 启动四轮适配器。Gazebo 车辆接口已包含适配器，保持此参数为 false。独立入口用 `planner_config` 指定标定文件。仿真时所有节点统一设置 `use_sim_time:=true`。执行需提供 Autoware 系统、换挡和急停接口，包括 `/system/operation_mode/state`、`/autoware/state`、`/vehicle/status/control_mode`、挡位、转角、速度、定位加速度、控制门所需的心跳和安全监控输入。没有这些信号时只验证规划，禁止伪造授权。

## 数据与验收条件

- 全局地图为 `/map/global_costmap`，类型 `nav_msgs/msg/OccupancyGrid`，可靠、瞬态本地。使用静态或地图变化时更新的地图。局部地图为 `/perception/occupancy_grid_map/map`，同类型，允许 best effort，超时 0.45 s。两者和 `/localization/kinematic_state` 均在 map 坐标系。旋转栅格原点可用。全局默认 100、局部默认 65 及以上视为障碍，未知格和越界禁行。全局图中 1 到 99 的膨胀代价参与搜索。局部图要覆盖车体和制动距离。
- 只验证导航全局路径时，默认未启用货叉的配置下，全局图和持续更新的定位即可。检查 `/planning/anlorx/global_path`，类型 `nav_msgs/msg/Path`。任务状态、原因和候选命令见 `/planning/anlorx/plan`。HOLD 表示等候条件，FAULT 导致 ABORTED，需要排除故障后清除任务。
- 车身参考点为两轴中点。ACKERMANN 使用等效单轨转角，左右轮按各自转动半径分解。自由导航速度默认 0.70 m/s。MPPI 每轮采样 72 条、每条 18 步、每步 0.2 s，按最新局部栅格重复优化。持续受阻可在局部窗口重新搜索后接回原路径。没有动态目标轨迹预测，不能保证穿行于移动物体之间。
- 到达目标 XY 的阈值为 0.03 m。停稳后按最短角误差旋转。路网和自由导航都在每周期检查余下的旋转扫掠区。整段空间不足时禁止起转，旋转中按余量限速并减速至停，当前轮廓已碰撞或反馈无效时直接请求停车。自由导航角度容差 0.034 rad，连续静止 1 s 后再复核位置、里程计和轮速。上述数值是判定条件，真实精度取决于定位、轮胎、底盘和通信延迟。
- 轮端消息、机械限位和底盘接入参见[四轮控制说明](../../../common/messages/anlorx_autoware_msgs/anlorx_control_msgs/README.md)。

在空旷测试地图上，已有持续定位和全局栅格后，可以用以下方式请求一个航向为 180° 的目标。

```bash
ros2 service call /planning/set_waypoint_route autoware_planning_msgs/srv/SetWaypointRoute \
  "{header: {frame_id: map}, goal_pose: {position: {x: 5.0, y: 0.0}, orientation: {z: 1.0, w: 0.0}}, waypoints: []}"
ros2 topic echo /planning/anlorx/plan
ros2 service call /planning/clear_route autoware_planning_msgs/srv/ClearRoute '{}'
```

## 托盘与两轴货叉

**默认 `fork.calibrated: false`。** 项目没有随车货叉的实测行程、负载数据、托盘感知或对应的执行器驱动。此时取卸货任务报 FAULT，普通导航只用原车轮廓。实际装有货叉的车辆必须先核实外廓和限位，再启用这套配置。请复制 [four_ws.param.yaml](config/four_ws.param.yaml) 逐项标定。长度单位 m，速度 m/s，角度 rad。右侧伸出时 `slide_m` 为负，升高时 `height_m` 增大。参数 `mount_x` 为货叉中心相对车体的前后偏置，`tip_right` 为居中时叉尖到车体中心线的右向距离，`slide_out` 是向右伸出量，`loaded_right` 是滑台居中时带货外廓。检查负载是否超出前后边界，确认 90° 横移所需的转角行程。不得直接把示例参数作为实车标定。

`AnlorxTask.target` 是叉孔入口中心。局部 +X 指向孔内，目标车身偏航等于该角度加 90°。卸货点使用同样的叉孔约定。准备位在终位左侧 `approach` 米。取货用 `kind=2`，卸货用 `kind=3`，`fork_height_m` 是插入或放下时叉高。每次请求给新 UUID、map 坐标和当前时间。取货期间感知以至少 10 Hz 在 `/perception/anlorx/pallet` 发布相同类型的目标、时间和 `pallet_id`。识别超时 0.35 s、位置变化超过 0.12 m 或角度变化超过 0.12 rad 时暂停。以下片段用于已初始化的 rclpy 节点，发布者需在发现订阅端后再发单。

```python
from uuid import uuid4
from anlorx_control_msgs.msg import AnlorxTask

request = node.create_publisher(AnlorxTask, '/planning/anlorx/request', 1)

def dispatch(kind, x, y, pallet_id):
    msg = AnlorxTask()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.uuid.uuid = list(uuid4().bytes)
    msg.kind, msg.pallet_id, msg.fork_height_m = kind, pallet_id, 0.20
    msg.target.position.x, msg.target.position.y = float(x), float(y)
    msg.target.orientation.w = 1.0  # 叉孔朝 map +X，车头朝 map +Y
    request.publish(msg)

# 空闲时 dispatch(AnlorxTask.PICK, 5, 2, 'P01')
# 完成并清除取货任务后 dispatch(AnlorxTask.DROP, 12, 3, 'P01')
```

| 阶段 | 动作和反馈 |
| --- | --- |
| TRANSIT、TRACK、ROTATE | 货叉收回且在运输高度，带载状态与任务一致。全局搜索准备位，必要时在安全空间内转正。 |
| LEVEL、EXTEND | 车体停稳后调高、向右伸出，检查机械限位。 |
| INSERT | 四轮 CRAB 右移，持续纠正纵向和偏航误差。对齐后等待插入确认。 |
| TRANSFER | 取货抬升、卸货降低，需要插入和载荷传感器确认。 |
| RETREAT、RETRACT、STOW | 向左横移退出，确认脱离后收回滑台，调到运输高度。 |
| DONE、FAULT | 停止两轴，分别报告完成或故障。故障后禁止自动续作。 |

驱动在 `/vehicle/status/anlorx_fork` 发布 `anlorx_vehicle_msgs/msg/AnlorxForkStatus`，时间和 frame 必须有效，frame 为 base_link。需要实际高度、侧移量、回零、健康、允许动作、四个限位、载荷和插入反馈。`inserted` 表示正在与固定取卸位置接合，退出后应解除，带载运输只保留 `loaded`。反馈超时 0.2 s。驱动订阅 `/vehicle/command/anlorx_fork` 的 `anlorx_control_msgs/msg/AnlorxForkCommand`，检查 enable、时间戳和 valid_until，过期或失联停止并保持负载。驱动独立执行限位、急停、防坠和过载保护。货叉动作需要控制门回传 `fork_request=FORK_ENABLE`，暂停、缓停和急停均撤销授权。

若托盘占用局部栅格，感知还应在 `/perception/anlorx/pallet_mask` 发布 `anlorx_vehicle_msgs/msg/AnlorxPalletMask`。与局部图使用相同的 frame、时间戳和当前任务的托盘 ID，cells 为仅被该托盘占用的升序索引 `y * width + x`。不确定或混合障碍格不能标记。只有进叉、交接、退出阶段在受限接触区允许该标记，不清除车体、静态障碍或未知格。托盘应作为可移动物体进入局部图，全局图保留永久障碍。若无可靠分割，保持占用并停车。

## 验收建议

先在空载、隔离的仿真环境检查方向和制动，再验证故障场景。覆盖路网到路外及反向交界无额外停车、狭窄处无法转正、旋转中新增障碍、局部图超时、换向、任务清除、托盘识别丢失、插入不到位、滑台触限和带载退出。对比 `/planning/anlorx/plan`、`/control/command/control_cmd`、四轮实测速度和最终定位。单独的 C++ 测试可用 `c++ -std=c++17 -O2 -Iinclude test/core.cpp -o test_four_ws && ./test_four_ws` 运行，覆盖算法和理想模型，不验证 ROS 时序或硬件性能。
