"""Resolve installed or source workspace data and fail before opening devices."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction, SetEnvironmentVariable, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def default_floor():
    share = Path(get_package_share_directory('autoware_launch'))
    for origin in (share, Path(__file__).resolve(), Path.cwd()):
        for parent in (origin, *origin.parents):
            if parent.name == 'Anlorx_ws' or (parent / 'Anlorx_data').is_dir():
                root = parent.parent if parent.name == 'Anlorx_ws' else parent
                return root / 'Anlorx_data' / 'floor1'
    return Path.home() / 'Anlorx_data' / 'floor1'


def cyclone_actions(context):
    if context.environment.get('RMW_IMPLEMENTATION') != 'rmw_cyclonedds_cpp':
        return []
    if context.environment.get('CYCLONEDDS_URI'):
        return [LogInfo(msg='4WS Cyclone DDS: preserving existing CYCLONEDDS_URI')]
    path = Path(get_package_share_directory('autoware_launch')) / 'config/real_4ws/cyclonedds.xml'
    if not path.is_file():
        raise FileNotFoundError(f'Missing 4WS Cyclone DDS profile: {path}')
    actions = [
        SetEnvironmentVariable(name='CYCLONEDDS_URI', value=path.as_uri()),
        LogInfo(msg=f'4WS Cyclone DDS: {path} (SPDP multicast, unicast data)'),
    ]
    for key, requested in [('rmem_max', 8388608), ('wmem_max', 4194304)]:
        try:
            limit = int((Path('/proc/sys/net/core') / key).read_text().strip())
        except (OSError, ValueError):
            continue
        if limit < requested:
            actions.append(LogInfo(msg=(
                f'4WS Cyclone DDS: net.core.{key}={limit} limits the requested '
                f'{requested} bytes. See REAL_4WS.md for on-board checks.')))
    return actions


def cloud_actions(context):
    def on(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)

    live = on('sensing') and on('launch_lidar_fusion')
    shared = on('with_autoware') and on('lidar_intra_process') and on('lidar_share_container')
    direct = live and shared and on('perception')
    public = '/sensing/lidar/concatenated/pointcloud'
    source = '/sensing/lidar/concatenated/perception' if direct else public
    container = '/pointcloud_container' if shared else '/real_4ws_lidar_container'
    actions = [
        SetLaunchConfiguration('lidar_perception_input', source),
        LogInfo(msg=f'4WS V5: container={container}, perception_input={source}, '
                    f'launch_share={get_package_share_directory("autoware_launch")}'),
    ]
    # A replay without the live merger has no RViz preview publisher.
    if not live and LaunchConfiguration('rviz_config_name').perform(context) == 'real_4ws.rviz':
        actions.append(SetLaunchConfiguration('rviz_config_name', 'autoware.rviz'))
    return actions


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    def enabled(key):
        return IfCondition(LaunchConfiguration(key)).evaluate(context)

    root = (Path(arg('map_path')).expanduser() if arg('map_path') else default_floor()).resolve()
    vehicle = Path(get_package_share_directory('four_ws_vehicle_description'))
    info = yaml.safe_load((vehicle / 'config/vehicle_info.param.yaml').read_text(encoding='utf8'))
    radius = float(info['/**']['ros__parameters']['wheel_radius'])
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError('Invalid wheel_radius in vehicle_info.param.yaml')
    actions = [SetLaunchConfiguration('map_path', str(root)),
               SetLaunchConfiguration('wheel_radius', str(radius))]
    actions.extend(cloud_actions(context))
    if enabled('sensing') and enabled('lidar_cyclone_profile') and (
            enabled('launch_sensing_driver') or enabled('launch_lidar_fusion')):
        actions.extend(cyclone_actions(context))
    if enabled('enable_tx'):
        auth = int(arg('authorization_id'), 0)
        if not 0 <= auth <= 0x1fffffff or auth in (0x224, 0x29a, 0x29c):
            raise ValueError('Set authorization_id to the confirmed NModel permission frame ID')
        actions.append(SetLaunchConfiguration('authorization_id', str(auth)))

    if not enabled('with_autoware'):
        return actions
    required = []
    if enabled('map'):
        required.extend([root / arg('pointcloud_map_file'), root / arg('lanelet2_map_file'),
                         root / 'map_projector_info.yaml', root / 'pointcloud_map_metadata.yaml'])
        if enabled('launch_grid_map'):
            grid = root / arg('grid_map_file')
            required.append(grid)
            if grid.is_file():
                data = yaml.safe_load(grid.read_text(encoding='utf8'))
                required.append(grid.parent / data['image'])
    if arg('route_file'):
        if not enabled('api') or not enabled('planning'):
            raise ValueError('route_file requires api and planning')
        route = root / arg('route_file')
        required.append(route)
        actions.append(Node(package='autoware_launch', executable='load_4ws_route.py',
                            output='screen', arguments=[str(route)]))
    missing = [str(p) for p in required if not p.exists()]
    if missing:
        raise FileNotFoundError('Missing floor data: ' + ', '.join(missing) +
                                '. Check map_path or use with_autoware:=false for hardware only.')
    actions.insert(0, LogInfo(msg='4WS data directory: ' + str(root)))
    return actions


def generate_launch_description():
    return LaunchDescription([OpaqueFunction(function=setup)])
