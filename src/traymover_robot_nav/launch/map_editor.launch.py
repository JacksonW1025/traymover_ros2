"""Launch interactive RViz2 2D occupancy map editor for cached PCD maps."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav_share = get_package_share_directory('traymover_robot_nav')
    default_rviz = os.path.join(nav_share, 'rviz', 'map_editor.rviz')

    map_yaml = LaunchConfiguration('map_yaml')
    pcd_path = LaunchConfiguration('pcd_path')
    pcd_voxel = LaunchConfiguration('pcd_voxel')
    rviz_config = LaunchConfiguration('rviz_config')
    use_rviz = LaunchConfiguration('use_rviz')

    editor_node = Node(
        package='traymover_robot_nav',
        executable='map_2d_editor_node.py',
        name='map_2d_editor',
        output='screen',
        arguments=[
            '--map-yaml', map_yaml,
            '--pcd-path', pcd_path,
            '--pcd-voxel', pcd_voxel,
        ],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_map_editor',
        output='screen',
        arguments=['-d', rviz_config],
        condition=IfCondition(use_rviz),
    )

    shutdown_on_rviz_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=rviz_node,
            on_exit=[EmitEvent(event=Shutdown(reason='RViz map editor closed'))],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'map_yaml',
            description='Absolute path to the cached 2D map YAML file to edit.',
        ),
        DeclareLaunchArgument(
            'pcd_path',
            default_value='',
            description='Optional source 3D PCD path for toggleable reference overlay.',
        ),
        DeclareLaunchArgument(
            'pcd_voxel',
            default_value='0.15',
            description='Voxel downsample size (m) for optional 3D PCD reference overlay.',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=default_rviz,
            description='RViz2 configuration file for the 2D map editor.',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 window alongside the map editor node.',
        ),
        editor_node,
        rviz_node,
        shutdown_on_rviz_exit,
    ])
