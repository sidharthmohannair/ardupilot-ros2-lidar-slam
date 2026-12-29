"""Start the lidar bridge, MAVROS, Cartographer and our helper programs.

With rviz:=true it also opens RViz and shows the map while the drone builds it.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mavros = os.path.join(get_package_share_directory('mavros'), 'launch')
    share = get_package_share_directory('indoor_slam')
    config = os.path.join(share, 'config')
    show = IfCondition(LaunchConfiguration('rviz'))
    return LaunchDescription([
        DeclareLaunchArgument('fcu_url', default_value='udp://:14550@127.0.0.1:14555'),
        DeclareLaunchArgument('rviz', default_value='false'),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            arguments=[
                '/lidar/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            ]),
        Node(
            package='mavros', executable='mavros_node', namespace='mavros', output='screen',
            parameters=[
                os.path.join(mavros, 'apm_pluginlists.yaml'),
                os.path.join(mavros, 'apm_config.yaml'),
                {'fcu_url': LaunchConfiguration('fcu_url')},
            ]),
        Node(
            package='cartographer_ros', executable='cartographer_node', output='screen',
            arguments=['-configuration_directory', config,
                       '-configuration_basename', 'cartographer.lua'],
            remappings=[('points2', '/flat_scan')]),
        Node(package='indoor_slam', executable='flat_scan', output='screen'),
        Node(package='indoor_slam', executable='slam_to_ardupilot', output='screen'),
        Node(package='indoor_slam', executable='land_if_silent', output='screen'),
        # Only to look at: turns Cartographer's small maps into one picture
        Node(
            package='cartographer_ros', executable='cartographer_occupancy_grid_node',
            arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
            condition=show),
        Node(
            package='rviz2', executable='rviz2',
            arguments=['-d', os.path.join(share, 'rviz', 'indoor.rviz')],
            condition=show),
    ])
