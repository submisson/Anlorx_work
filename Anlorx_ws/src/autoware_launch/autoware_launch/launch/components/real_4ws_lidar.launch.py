"""Use the existing Autoware cloud process or a standalone hardware container."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def enabled(context, key):
    return LaunchConfiguration(key).perform(context).lower() in ("true", "1")


def make_container(context):
    nodes = []
    ipc = [{"use_intra_process_comms": enabled(context, "lidar_intra_process")}]
    host_windows = enabled(context, "livox_realtime_pointcloud")
    if enabled(context, "launch_sensing_driver"):
        nodes.extend([
            ComposableNode(
                package="rslidar_sdk",
                plugin="robosense::lidar::RsLidarComponent",
                name="rslidar_sdk",
                namespace="/",
                parameters=[{
                    "config_path": LaunchConfiguration("rslidar_config"),
                    "host_frame_period_ms": 100 if host_windows else 0,
                }],
                extra_arguments=ipc,
            ),
            ComposableNode(
                package="livox_ros_driver2",
                plugin="livox_ros::DriverNode",
                name="livox_lidar_publisher",
                namespace="/",
                parameters=[{
                    "xfer_format": 0,
                    "multi_topic": 1,
                    "data_src": 0,
                    "output_data_type": 0,
                    "frame_id": "livox_frame",
                    "publish_freq": 10.0,
                    "realtime_pointcloud": host_windows,
                    "user_config_path": LaunchConfiguration("livox_config"),
                    "lidar_output_config_path": LaunchConfiguration("livox_output"),
                }],
                extra_arguments=ipc,
            ),
        ])
    if enabled(context, "launch_lidar_fusion"):
        base = FindPackageShare("four_ws_sensor_kit_launch")
        feed = LaunchConfiguration("lidar_perception_input").perform(context)
        branches = {"preview_topic": "/sensing/lidar/concatenated/preview"}
        if feed != "/sensing/lidar/concatenated/pointcloud":
            branches["perception_topic"] = feed
        nodes.append(ComposableNode(
            package="four_ws_sensor_kit_launch",
            plugin="mid360::Merger",
            name="mid360_cloud_merger",
            namespace="/sensing/lidar",
            parameters=[
                LaunchConfiguration("merger_param_path"),
                branches,
                {
                    "use_sim_time": False,
                    "crop_box_filter_self_param_path": PathJoinSubstitution(
                        [base, "config", "crop_box_filter_self.param.yaml"]),
                    "crop_box_filter_mirror_param_path": PathJoinSubstitution(
                        [base, "config", "crop_box_filter_mirror.param.yaml"]),
                },
            ],
            extra_arguments=ipc,
        ))
    if not nodes:
        return []

    if all(enabled(context, key) for key in (
            "with_autoware", "lidar_share_container", "lidar_intra_process")):
        # LoadComposableNodes waits asynchronously for the container service.
        # Autoware launches it once, together with the other cloud consumers.
        return [
            LogInfo(msg="LiDAR V5: loading into /pointcloud_container with Autoware"),
            LoadComposableNodes(
                target_container="/pointcloud_container",
                composable_node_descriptions=nodes,
            ),
        ]

    return [ComposableNodeContainer(
        name="real_4ws_lidar_container",
        namespace="/",
        package="rclcpp_components",
        executable="component_container_mt",
        parameters=[{"thread_num": 2}],
        composable_node_descriptions=nodes,
        output="both",
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("launch_sensing_driver"),
        DeclareLaunchArgument("launch_lidar_fusion"),
        DeclareLaunchArgument("lidar_intra_process"),
        DeclareLaunchArgument("with_autoware", default_value="false"),
        DeclareLaunchArgument("lidar_share_container", default_value="false"),
        DeclareLaunchArgument("lidar_perception_input",
                              default_value="/sensing/lidar/concatenated/pointcloud"),
        DeclareLaunchArgument("rslidar_config"),
        DeclareLaunchArgument("livox_config"),
        DeclareLaunchArgument("livox_output"),
        DeclareLaunchArgument("livox_realtime_pointcloud"),
        DeclareLaunchArgument("merger_param_path"),
        OpaqueFunction(function=make_container),
    ])
