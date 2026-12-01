"""统一启动 Adaptive-LIO 原子协议前端、T-DT 定位后端及可选的 Livox 驱动。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """声明公共入口参数，并分别透传给驱动、前端与后端启动文件。"""
    adaptive_lio = FindPackageShare('adaptive_lio')
    backend = FindPackageShare('backend')
    livox_driver = FindPackageShare('livox_ros_driver2')

    defaults = {
        'frontend_config': PathJoinSubstitution([adaptive_lio, 'config', 'adaptive_lio.yaml']),
        'backend_config': PathJoinSubstitution([backend, 'config', 'backend.yaml']),
        'driver': 'false',
        'driver_multi_topic': '0',
        'driver_config': PathJoinSubstitution([livox_driver, 'config', 'MID360_config.json']),
        'input_type': '',
        'lidar_topic': '',
        'aux_lidar_topic': '',
        'imu_topic': '',
        'gnorm': '0.0',
        'use_sim_time': 'false',
        'wait_for_start': 'false',
        'reset_mode': 'warm',
        # 运行期输入中断由后端协调前端换代。
        'coordinated_reset': 'true',
        'odom_frame': 'odom',
        'sensor_frame': 'imu',
        'body_frame': '',
        'publish_tf': 'true',
        'publish_base_link_tf': 'true',
        'frontend_cloud_voxel': '0.0',
        'mode': 'config',
        'prior_map': '',
        'rviz': 'false',
    }
    args = {key: LaunchConfiguration(key) for key in defaults}

    frontend_forwarded = (
        'input_type',
        'lidar_topic',
        'aux_lidar_topic',
        'imu_topic',
        'gnorm',
        'use_sim_time',
        'wait_for_start',
        'reset_mode',
        'coordinated_reset',
        'odom_frame',
        'sensor_frame',
        'body_frame',
        'publish_tf',
        'publish_base_link_tf',
        'frontend_cloud_voxel',
    )
    backend_forwarded = ('use_sim_time', 'mode', 'prior_map', 'rviz',
                             'odom_frame', 'sensor_frame', 'body_frame')

    return LaunchDescription(
        [
            *(DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([livox_driver, 'launch', 'msg_MID360_launch.py'])
                ),
                launch_arguments={
                    'multi_topic': args['driver_multi_topic'],
                    'user_config_path': args['driver_config'],
                }.items(),
                condition=IfCondition(args['driver']),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([adaptive_lio, 'launch', 'run.launch.py'])
                ),
                launch_arguments={
                    'config': args['frontend_config'],
                    **{key: args[key] for key in frontend_forwarded},
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([backend, 'launch', 'backend.launch.py'])
                ),
                launch_arguments={
                    'config_file': args['backend_config'],
                    **{key: args[key] for key in backend_forwarded},
                }.items(),
            ),
        ]
    )
