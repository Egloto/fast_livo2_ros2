import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('fast_livo')

    rviz_arg = DeclareLaunchArgument('rviz', default_value='true')

    avia_config = os.path.join(pkg_dir, 'config', 'avia_ros2.yaml')
    camera_config = os.path.join(pkg_dir, 'config', 'camera_pinhole_ros2.yaml')
    rviz_config = os.path.join(pkg_dir, 'rviz_cfg', 'fast_livo2.rviz')

    mapping_node = Node(
        package='fast_livo',
        executable='fastlivo_mapping',
        name='laserMapping',
        output='screen',
        parameters=[avia_config, camera_config],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('rviz')),
        additional_env={'LD_PRELOAD': '/lib/x86_64-linux-gnu/libpthread.so.0'},
    )

    return LaunchDescription([
        rviz_arg,
        mapping_node,
        rviz_node,
    ])
