"""Step 1: build the warehouse map with SLAM.

Starts the PyBullet warehouse, slam_toolbox (online async) and the map explorer,
which drives a tour of the aisles and saves the map at the end.

    ros2 launch warehouse_bringup mapping.launch.py
    ros2 launch warehouse_bringup mapping.launch.py explore:=false   # drive yourself
        (arrow keys in the PyBullet window, then: ros2 run warehouse_nav save_map)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory('warehouse_nav')
    bringup_share = get_package_share_directory('warehouse_bringup')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    explore = LaunchConfiguration('explore')
    save_path = LaunchConfiguration('save_path')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='PyBullet window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('explore', default_value='true',
                              description='Drive the mapping tour automatically'),
        DeclareLaunchArgument('save_path', default_value=os.path.expanduser('~/maps/warehouse_map'),
                              description='Where the finished map is saved (no extension)'),

        Node(package='warehouse_sim', executable='warehouse_sim_node', output='screen',
             parameters=[{'gui': ParameterValue(gui, value_type=bool)}]),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen',
             parameters=[os.path.join(nav_share, 'config', 'slam_toolbox_mapping.yaml'),
                         {'use_sim_time': False}]),
        Node(package='warehouse_nav', executable='map_explorer', output='screen',
             parameters=[{'autostart': ParameterValue(explore, value_type=bool),
                          'save_path': ParameterValue(save_path, value_type=str)}]),
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(bringup_share, 'rviz', 'warehouse.rviz')],
             condition=IfCondition(rviz)),
    ])
