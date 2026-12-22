from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        'port': ('/dev/imu', str), 'baudrate': ('230400', int),
        'frame_id': ('base_link', str), 'gps_frame_id': ('', str),
        'imu_topic': ('/sensing/imu/imu_raw', str), 'gps_topic': ('/sensing/gnss/fix', str),
        'asensing_topic': ('ASENSING_INS', str), 'publish_asensing_msg': ('true', bool),
        'vehicle_frame_output': ('true', bool), 'gps_imu_axis_compatible': ('false', bool),
        'gps_imu_covariance_compatible': ('false', bool), 'legacy_gps_status': ('false', bool),
        'orientation_enu': ('false', bool), 'use_gps_time': ('false', bool),
        'gps_utc_leap_seconds': ('18', int), 'frame_mode': ('auto', str),
        'qos_depth': ('100', int), 'qos_reliable': ('true', bool),
        'poll_interval_ms': ('1', int), 'auto_idle_ms': ('20', int),
        'reconnect_ms': ('1000', int), 'use_sim_time': ('false', bool),
    }
    args = [DeclareLaunchArgument(k, default_value=v[0]) for k,v in defaults.items()]
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=v[1]) for k,v in defaults.items()}
    return LaunchDescription(args + [Node(package='ins', executable='ins', name='ins',
                                         output='screen', parameters=[params])])
