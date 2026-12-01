import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

cur_path = os.path.split(os.path.realpath(__file__))[0] + '/'
cur_config_path = os.path.normpath(os.path.join(cur_path, '..', 'config'))
default_user_config_path = os.path.join(cur_config_path, 'MID360_config.json')


def generate_launch_description():
    """启动 Livox Mid-360 ROS 2 驱动，默认单雷达发布 /livox/lidar 与 /livox/imu。"""
    defaults = {
        'xfer_format': '1',       # 0-PointCloud2(PointXYZRTL), 1-customized pointcloud format
        'multi_topic': '0',       # 0-All LiDARs share /livox/lidar & /livox/imu, 1-One LiDAR one topic
        'data_src': '0',          # 0-lidar
        'publish_freq': '10.0',   # Hz: 5.0, 10.0, 20.0, 50.0
        'output_data_type': '0',
        'frame_id': 'livox_frame',
        'lvx_file_path': '/home/livox/livox_test.lvx',
        'cmdline_input_bd_code': 'livox0000000001',
        'user_config_path': default_user_config_path,
    }

    livox_ros2_params = [
        {'xfer_format': ParameterValue(LaunchConfiguration('xfer_format'), value_type=int)},
        {'multi_topic': ParameterValue(LaunchConfiguration('multi_topic'), value_type=int)},
        {'data_src': ParameterValue(LaunchConfiguration('data_src'), value_type=int)},
        {'publish_freq': ParameterValue(LaunchConfiguration('publish_freq'), value_type=float)},
        {'output_data_type': ParameterValue(LaunchConfiguration('output_data_type'), value_type=int)},
        {'frame_id': LaunchConfiguration('frame_id')},
        {'lvx_file_path': LaunchConfiguration('lvx_file_path')},
        {'user_config_path': LaunchConfiguration('user_config_path')},
        {'cmdline_input_bd_code': LaunchConfiguration('cmdline_input_bd_code')},
    ]

    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=livox_ros2_params,
    )

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
            livox_driver,
        ]
    )
