# ROS 2 Humble / Anlorx_ws 编译修复

此版本基于用户提供的原始驱动源码修改。`src/`、`msg/`、`config/`、`launch_ROS2/` 均保留不变。

## 修复项

- 将 ROS 2 清单作为正式的 `package.xml` 随源码提供，不依赖原 `build.sh` 生成文件。
- 保留 `rosidl_interface_packages` 组声明，补充源码实际使用的 `builtin_interfaces` 和 Python launch 依赖。
- CMake 默认 ROS 2，并根据实际可用的 ROSIDL CMake 命令选择消息 typesupport API；Humble 不再依赖外部传入 `DISTRO_ROS`。ROS 2 默认 C++17。
- 不再忽略 `package.xml`，防止文件未纳入版本管理。
- `build.sh` 改为非破坏性 ROS 2 编译入口，支持 `src/sensing/SDK/livox_ros_driver2` 这样的深层目录；不删除工作空间 build/install/devel。此交付的清单是 ROS 2 版，不再通过脚本切换 ROS 1。
- 原 ROS 1 源码、清单模板和启动文件保留。压缩包不含原 `.git` 目录，以免覆盖用户本地 Git 历史。

## 使用现有 make.sh（推荐）

备份你原驱动目录到工作空间之外，或者只覆盖修改的文件（CMakeLists.txt、package.xml、package_ROS2.xml、.gitignore、build.sh、README_HUMBLE_CN.md）。原有雷达 IP 和标定配置请保留。

在未自动 source 旧工作空间的 Bash 终端中运行：

```bash
source /opt/ros/humble/setup.bash
cd ~/Anlorx_work2/Anlorx_ws
# 只清理该驱动的 CMake 缓存和旧构建，不清理其他包。
rm -rf build/livox_ros_driver2
colcon list | grep -w livox_ros_driver2
./make.sh livox_ros_driver2
```

若不需要自定义 make.sh，可以直接执行：

```bash
colcon build --executor sequential --symlink-install \
  --packages-up-to livox_ros_driver2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
```

## 最小修复（不替换源码）

若只处理本次 package.xml 报错：

```bash
cd ~/Anlorx_work2/Anlorx_ws
cp src/sensing/SDK/livox_ros_driver2/package_ROS2.xml \
   src/sensing/SDK/livox_ros_driver2/package.xml
rm -rf build/livox_ros_driver2
colcon build --executor sequential --symlink-install \
  --packages-up-to livox_ros_driver2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DROS_EDITION=ROS2 -DDISTRO_ROS=humble
```

## 检查

```bash
source install/setup.bash
ros2 pkg prefix livox_ros_driver2
ros2 interface show livox_ros_driver2/msg/CustomMsg
ros2 interface show livox_ros_driver2/msg/CustomPoint
```

例如 MID-360（先检查 config/MID360_config.json 的 IP 和端口）：

```bash
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

本次日志中的 pointcloud_to_grid 前缀不存在是旧工作空间环境变量残留，与缺少 package.xml 无直接关系。pcap warning 是 PCL 的可选功能警告，不是此次失败原因。需要 PCL 的 pcap 支持时可安装 libpcap-dev 并重新配置 PCL（若系统 PCL 已在编译时禁用该功能，仅安装 libpcap-dev 不一定启用）。

注意：仍需正常安装 Livox-SDK2、ROS 2 Humble 与原驱动的依赖。本修复在未安装 ROS 2 的环境完成静态检查，未实际执行 colcon 全量编译或连接雷达验证。后续如有其他 CMake 或链接错误，请以新日志为准。
