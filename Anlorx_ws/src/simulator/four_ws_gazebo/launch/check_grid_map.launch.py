"""Check the requested map before starting the simulator and Autoware processes."""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def check_grid_map(context):
    package = Path(get_package_share_directory('four_ws_gazebo'))
    world = Path(LaunchConfiguration('world').perform(context)).expanduser()
    grid = Path(LaunchConfiguration('grid_map_path').perform(context))
    yard = (package / 'worlds/yard.world').resolve()
    if world.resolve() != yard and grid.resolve() == (package / 'map/grid_map.yaml').resolve():
        raise RuntimeError(f'The bundled grid is for yard.world. Set grid_map_path for {world}.')
    try:
        with grid.open(encoding='utf-8') as stream:
            image = yaml.safe_load(stream)['image']
        if not isinstance(image, str) or not image:
            raise ValueError('Missing image path')
        with (grid.parent / image).open('rb') as stream:
            if not stream.read(1):
                raise ValueError(f'Empty map image {image}')
    except (OSError, KeyError, ValueError, TypeError, yaml.YAMLError) as error:
        raise RuntimeError(
            f'Cannot load grid_map_path={grid}: {error}. Check the YAML and image paths. '
            'For the bundled yard.world omit map_path and grid_map_path.') from error


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world'),
        DeclareLaunchArgument('grid_map_path'),
        OpaqueFunction(function=check_grid_map),
    ])
