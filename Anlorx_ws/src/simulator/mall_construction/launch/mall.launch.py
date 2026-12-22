"""Standalone (default) or original four_ws_gazebo backend, same mall world."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mall_construction.model import configure


def share(name):
    return Path(get_package_share_directory(name))


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    pkg = share('mall_construction')
    world = str(Path(arg('world')).expanduser().resolve(strict=True))
    pattern = str(Path(arg('pattern_csv')).expanduser().resolve(strict=True)) if arg('pattern_csv') else ''
    def prepend(name, directory):
        return SetEnvironmentVariable(name, str(directory) + (os.pathsep + os.environ[name] if os.environ.get(name) else ''))
    env = [prepend('GAZEBO_MODEL_PATH', pkg/'models'),
           prepend('GAZEBO_PLUGIN_PATH', Path(get_package_prefix('mall_construction'))/'lib')]
    args = {k:arg(k) for k in ('gui','x','y','z','yaw','points_per_frame')}
    if arg('backend') == 'original':
        return env + [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('four_ws_gazebo')/'launch/simulation.launch.py')),
                      launch_arguments=dict(args, world=world, pattern_csv=pattern).items())]
    if arg('backend') != 'standalone':
        raise ValueError('backend must be standalone or original')
    desc = configure(pkg/'urdf/four_ws.urdf', pkg/'config', pkg, pkg/'config', int(arg('points_per_frame')), pattern)
    root = ET.fromstring(desc)
    root.find(".//plugin[@name='four_ws_drive']").set('filename','libmall_four_ws_drive.so')
    root.find(".//plugin[@name='four_ws_mid360']").set('filename','libmall_mid360.so')
    desc = ET.tostring(root,encoding='unicode')
    gazebo = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('gazebo_ros')/'launch/gazebo.launch.py')),
                launch_arguments={'world':world,'gui':arg('gui'),'verbose':'true','params_file':str(pkg/'config/gazebo.yaml')}.items())
    state = Node(package='robot_state_publisher', executable='robot_state_publisher',
                parameters=[{'robot_description':ParameterValue(desc,value_type=str),'use_sim_time':True,'publish_frequency':50.}])
    spawn = Node(package='gazebo_ros', executable='spawn_entity.py', output='screen',
                arguments=['-entity','four_ws','-topic','/robot_description','-timeout','120', '-x',arg('x'),'-y',arg('y'),'-z',arg('z'),'-Y',arg('yaw')])
    def on_exit(event, context):
        return [EmitEvent(event=Shutdown(reason='Vehicle spawn failed'))] if event.returncode else []
    return env+[gazebo,state,RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=on_exit)),spawn]


def generate_launch_description():
    defaults = dict(world=str(share('mall_construction')/'worlds/mall.world'), backend='standalone', gui='true',
                    x='-14',y='0',z='0.205',yaw='0',points_per_frame='1200',pattern_csv='')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=start)])
