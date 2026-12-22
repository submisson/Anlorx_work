# LI-Init ROS 2 Humble：RoboSense 32线稳定性修复版

基于用户上传的 LiDAR_IMU_Init_ROS2.zip 完整源码修改；保留原算法、消息、RViz、文档、其他配置和图像资源，移除 .git 历史。未获得崩溃 core/backtrace，不能确认此次 SIGSEGV 的唯一根因。

## 使用

1. 停止旧 LI-Init；把原源码目录移到工作空间 src 外备份（不要在 src 内保留第二份同名包）。将压缩包内 LiDAR_IMU_Init_ROS2 目录放入 ~/Anlorx_work/Anlorx_ws/src/。
2. 加载 ROS 2 Humble 和原有 livox_ros_driver2 依赖工作空间（若它在本工作空间，先确保其已构建）。原包仍依赖 PCL、Eigen、Ceres、OpenMP、Python 开发库和 Livox ROS2 消息。
3. 在工作空间执行：

```bash
cd ~/Anlorx_work/Anlorx_ws
source /opt/ros/humble/setup.bash
# 如 Livox 位于其他工作空间，先 source 该工作空间 install/setup.bash
colcon build --symlink-install --packages-select lidar_imu_init --cmake-clean-cache --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DLI_INIT_PARALLEL_SEARCH=OFF -DLI_INIT_ASYNC_KDTREE=OFF
source install/setup.bash
ros2 launch lidar_imu_init robosense32.launch.py
```

启动参数 `rviz:=false` 可以关闭 RViz；`imu_topic:=/driver/inertial/imu` 可覆盖上传配置中的 `/sensing/imu/imu_raw`。旧 `rs_airy.launch.py` 也保留，仍使用类型7，解析器与类型5共用。新启动文件默认使用 `config/robosense32.yaml`（类型5）。原有配置值 32线、10 Hz、3拆帧、500.0、30秒保持不变。雷达和 IMU 驱动需另行启动。

速腾 SDK 应发布 XYZIRT，`ring` UINT16、`timestamp` FLOAT64（秒）；`ts_first_point: true`，若 IMU 用主机时间则雷达也应采用主机时间基准。新解析器要求消息头与最早有效点时间差不超过5ms、有效点时间跨度大于0且不超过1秒；不满足则明确报错并退出，而不是用错误时间继续标定。检查实际时间戳，不能仅凭字段名确认同步正确。点云不要求按时间排序。类型5/7安全解析路径要求 feature_extract_en=false。其他型号未验证。

## 修复内容

- `src/laserMapping.cpp`：动态匹配缓存（逐字节标记而非 vector<bool>）；clear 后用 push_back；空特征/旧点云保护；参数检查；时间戳秒到 ROS Time 的正确转换；初始化后 IMU 缓冲补偿；非有限状态和异常显式退出；避免 fclose(nullptr)；结果文件路径修正；每秒进度判断修正。
- `include/LI_init/LI_init.cpp`：旋转雅可比动态扩容；对称特征分解与一对一轴匹配；进度值限制；批优化最少样本、序列重叠和时间间隔检查；修复均值滤波最后一个样本越界；匹配 IMU/LiDAR 样本对；检查 Ceres 返回结果。若批优化数据不足，停止并提示重新采集，不输出伪标定结果。
- `include/IMU_Processing.hpp`：首帧时间初始化、LIO 切换时刻初始化、非正时间间隔及非有限数值保护。
- `include/ikd-Tree/`：默认同步重建，默认禁用并行搜索；修复空子树重建、根节点/哨兵指针及空树重新插入。保留可选异步代码，但未验证，不建议开启。同步重建可能使处理延迟增加，尤其大点云。
- `src/preprocess.cpp`：RoboSense 5/7 共用 XYZIRT 解析，去掉硬编码 0.1 秒；时间字段检查、有效点过滤、排序和安全拆帧；修复空点云及部分 ring 越界风险。
- `CMakeLists.txt`：不再强制 Release/-O3，默认 RelWithDebInfo；支持可选 ASan/UBSan；创建 Log、result、PCD 目录。修复其余 launch 中错误包名及 ROS1 rospy 依赖。

## 标定结果

实际结果文件为编译时源码目录下 `result/Initialization_result.txt`，不是 install/share。启动时文件会被覆盖，完成后及时备份。需看到 Initialization done 和 Online Refinement 完成后再使用结果。标定时三轴充分运动，保持传感器刚性连接。不要将进度百分比当作最终精度。

## 调试与测试范围

本环境没有 ROS2/PCL/Eigen/Ceres 或传感器，无法进行完整 colcon 编译、真实 rosbag 或硬件复现。已运行 C++14 ASan/UBSan 的轴匹配/进度边界单元测试；ikd-Tree 算法测试在本地以简单点类型/allocator 替身编译，覆盖4000点、重复插入删除、清空再插入及重建，通过 ASan/UBSan。该测试不等同于真实 PCL ABI 或 ROS2 集成测试。Launch Python 语法及 YAML/XML 格式已检查。

真实 PCL 环境可独立执行测试（在包源码目录）：

```bash
g++ -std=c++14 -O1 -g -fsanitize=address,undefined -Iinclude tests/test_calibration_safety.cpp -o /tmp/test_calibration_safety && /tmp/test_calibration_safety
g++ -std=c++14 -O1 -g -fsanitize=address,undefined -pthread -Iinclude $(pkg-config --cflags pcl_common) tests/test_ikdtree.cpp include/ikd-Tree/ikd_Tree.cpp $(pkg-config --libs pcl_common) -o /tmp/test_ikdtree && /tmp/test_ikdtree
```

如仍崩溃，保留相同 rosbag，并使用带符号的二进制：

```bash
ros2 run --prefix 'gdb -q -ex run --args' lidar_imu_init li_init --ros-args -r __node:=laser_mapping --params-file "$(ros2 pkg prefix --share lidar_imu_init)/config/robosense32.yaml" -p point_filter_num:=3 -p max_iteration:=5 -p cube_side_length:=2000.0
```

GDB 停在 SIGSEGV 后执行 `bt full` 和 `thread apply all bt`。也可使用 `-DLI_INIT_SANITIZERS=ON` 重新构建（调试性能较慢）。如果实际 IMU 话题不同，GDB 命令追加 `-p common.imu_topic:=/driver/inertial/imu`。本修复不能保证消除所有未复现的错误。
