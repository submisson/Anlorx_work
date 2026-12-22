# ZED 2i 图像话题启动修复（原 Wrapper 5.6.1）

## 原因与改动范围

用户日志显示 SDK 5.6.1 已识别相机，但 NEURAL_LIGHT 模型优化仅到 6%。
在 `zed_camera_component_main.cpp` 中，`startCamera()` 调用 `mZed->open(mInitParams)`，
之后才初始化发布器和线程。因此 SDK 首次模型优化期间，节点可能已出现在 ROS 图中但还没有图像发布器。
此日志没有证明优化完成后仍然存在故障。Wrapper 5.1+ 的新话题名和按订阅需求发送数据也需要注意。

仅修改 ZED 2i 的型号配置 `zed_wrapper/config/zed2i.yaml`，并新增 `zed2i_rgbd.yaml`。
保留原 C++、通用配置、其他相机型号、launch 文件、软件包及许可证。
默认以 HD720@30 启动纯图像和原有 IMU，开启 RGB、左右目、原始、灰度和拼接双目图像的发布器。
关闭深度和位置跟踪（因此不提供深度、点云、里程计或动态定位 TF）；原静态 URDF TF 不受影响。
选用 CPU buffer 后端及非 NITROS 图像路径以方便普通 ROS 2 订阅；实际数据仍按需发布。
默认模式不使用 NEURAL_LIGHT，避免这次日志中的模型优化步骤，并不保证其他硬件/SDK 初始化问题不存在。

## 部署

在原工作空间中备份旧配置，然后将本源码包中的两个 YAML 复制至原项目 `zed_wrapper/config/`。
或在工作空间 src 下用完整源码替换旧项目（不要同时保留两份 ROS 软件包）。
在已 source 对应 ROS 2 发行版的终端中：

```bash
cd ~/Anlorx_work/Anlorx_ws
colcon build --symlink-install --packages-select zed_wrapper
source install/setup.bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i
```

如从头安装，需先按原 README 安装 ZED SDK、CUDA、ROS 2 和 zed_description/zed_msgs 等依赖，
再执行 rosdep 和完整 colcon build。此修复没有更改 C++，现有工作空间只需重新安装 zed_wrapper 的配置。

## 验证

在另一终端 source 同一工作空间：

```bash
cd ~/Anlorx_work/Anlorx_ws
source install/setup.bash
ros2 pkg prefix --share zed_wrapper
ros2 topic list -t | grep '/zed/zed_node/'
ros2 topic info -v /zed/zed_node/rgb/color/rect/image
ros2 topic hz /zed/zed_node/rgb/color/rect/image
```

`ros2 topic list` 仅确认话题是否被创建，`ros2 topic hz` 创建订阅后检查是否实际收到帧。
另可执行 `ros2 run rqt_image_view rqt_image_view`，选择 `/zed/zed_node/rgb/color/rect/image`。
如果已创建话题但仍无帧，可以尝试停止节点后使用 `enable_ipc:=false` 重启作为对照，并检查 QoS 和 `/diagnostics`。

## 恢复 RGB-D

关闭纯图像节点，在 ZED SDK 环境中运行：

```bash
/usr/local/zed/tools/ZED_Diagnostic -nrlo_light
```

成功优化后，在已经 source 工作空间的终端启动：

```bash
ros2 launch zed_wrapper zed_camera.launch.py camera_model:=zed2i \
  ros_params_override_path:="$(ros2 pkg prefix --share zed_wrapper)/config/zed2i_rgbd.yaml"
```

恢复原 NEURAL_LIGHT/FP16 深度、点云、位置跟踪和里程计配置，保留新图像发布配置。
若 SDK 在 RGB-D 模式下仍停在模型优化，检查 SDK 日志、GPU/TensorRT、模型缓存目录权限等。

## 测试范围

只进行了静态检查（YAML 解析、参数名称和源码匹配、配置合并和打包完整性）。
没有实际 ROS 2、ZED SDK、GPU 或 ZED 2i 硬件环境，无法进行真实编译或图像采集测试。
