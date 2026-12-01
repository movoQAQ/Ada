"""配置并启动 Adaptive-LIO 原子协议前端 ROS 2 节点。"""

import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


RETRY_STARTUP_EXIT_CODE = 75  # EstimatorStartup::kRetryStartupExitCode


def _launch_adaptive_lio(context):
    started = time.monotonic()
    retry_enabled = IfCondition(LaunchConfiguration('respawn')).evaluate(context)
    coordinated = IfCondition(LaunchConfiguration('coordinated_reset')).evaluate(context)

    params = {
        'config_file': LaunchConfiguration('config'),
        'lidar_topic': LaunchConfiguration('lidar_topic'),
        'aux_lidar_topic': LaunchConfiguration('aux_lidar_topic'),
        'imu_topic': LaunchConfiguration('imu_topic'),
        'input_type': LaunchConfiguration('input_type'),
        'gnorm': ParameterValue(LaunchConfiguration('gnorm'), value_type=float),
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'wait_for_start': ParameterValue(LaunchConfiguration('wait_for_start'), value_type=bool),
        'reset_mode': LaunchConfiguration('reset_mode'),
        'coordinated_reset': ParameterValue(
            LaunchConfiguration('coordinated_reset'), value_type=bool
        ),
        'odom_frame': LaunchConfiguration('odom_frame'),
        'sensor_frame': LaunchConfiguration('sensor_frame'),
        'body_frame': LaunchConfiguration('body_frame'),
        'publish_tf': ParameterValue(LaunchConfiguration('publish_tf'), value_type=bool),
        'publish_base_link_tf': ParameterValue(
            LaunchConfiguration('publish_base_link_tf'), value_type=bool
        ),
        'frontend_cloud_voxel': ParameterValue(
            LaunchConfiguration('frontend_cloud_voxel'), value_type=float
        ),
    }

    def attempt(retry=False, extra_env=None):
        return Node(
            package='adaptive_lio',
            executable='adaptive_lio',
            name='adaptive_lio_node',
            output='screen',
            parameters=[params],
            arguments=[
                f'--startup_elapsed_seconds={time.monotonic() - started:.6f}',
            ],
            additional_env=extra_env,
            on_exit=(
                retry_initial_start
                if retry_enabled and not coordinated and not retry
                else None
            ),
        )

    def retry_initial_start(event, ctx):
        if ctx.is_shutdown or event.returncode != RETRY_STARTUP_EXIT_CODE:
            return []
        trace_paths = {
            name: ctx.environment[name] + '.retry'
            for name in ('ADAPTIVE_LIO_IMU_TRACE', 'ADAPTIVE_LIO_OUTPUT_TRACE')
            if ctx.environment.get(name)
        }
        return [
            LogInfo(
                msg='Adaptive-LIO failed before first odometry. Retrying once within the startup deadline.'
            ),
            attempt(retry=True, extra_env=trace_paths or None),
        ]

    return [attempt()]


def generate_launch_description():
    adaptive_lio_dir = get_package_share_directory('adaptive_lio')
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'config',
                default_value=PathJoinSubstitution(
                    [adaptive_lio_dir, 'config', 'adaptive_lio.yaml']
                ),
                description='Path to the adaptive_lio YAML configuration file',
            ),
            DeclareLaunchArgument('lidar_topic', default_value=''),
            DeclareLaunchArgument('aux_lidar_topic', default_value=''),
            DeclareLaunchArgument('imu_topic', default_value=''),
            DeclareLaunchArgument('input_type', default_value=''),
            DeclareLaunchArgument('gnorm', default_value='0.0'),
            DeclareLaunchArgument('use_sim_time', default_value='false'),
            DeclareLaunchArgument('wait_for_start', default_value='false'),
            DeclareLaunchArgument('reset_mode', default_value='warm'),
            DeclareLaunchArgument('coordinated_reset', default_value='true'),
            DeclareLaunchArgument('odom_frame', default_value='odom'),
            DeclareLaunchArgument('sensor_frame', default_value='imu'),
            DeclareLaunchArgument('body_frame', default_value=''),
            DeclareLaunchArgument('publish_tf', default_value='true'),
            DeclareLaunchArgument('publish_base_link_tf', default_value='true'),
            DeclareLaunchArgument('frontend_cloud_voxel', default_value='0.0'),
            DeclareLaunchArgument('respawn', default_value='true'),
            OpaqueFunction(function=_launch_adaptive_lio),
        ]
    )
