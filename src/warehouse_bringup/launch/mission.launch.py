"""Step 2: localize on the saved map, navigate between stations, pick and place by hand.

Starts the PyBullet warehouse, Nav2 (map_server + AMCL + planner/controller),
the mission manager, and the webcam pose/hand pipeline that drives the arm.

    ros2 launch warehouse_bringup mission.launch.py map:=$HOME/maps/warehouse_map.yaml
    ros2 launch warehouse_bringup mission.launch.py use_camera:=false   # no webcam
Then send missions:
    ros2 run warehouse_nav mission goto shelf_A
or raise your free hand and hold up 1-4 fingers (see stations.yaml).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav_share = get_package_share_directory('warehouse_nav')
    bringup_share = get_package_share_directory('warehouse_bringup')
    nav2_share = get_package_share_directory('nav2_bringup')

    map_yaml = LaunchConfiguration('map')
    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    use_camera = LaunchConfiguration('use_camera')
    arm = LaunchConfiguration('arm')
    device_id = LaunchConfiguration('device_id')
    show_window = LaunchConfiguration('show_window')
    gestures = LaunchConfiguration('gesture_commands')
    params = LaunchConfiguration('params_file')

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'slam': 'False',
            'map': map_yaml,
            'use_sim_time': 'false',
            'params_file': params,
            'autostart': 'true',
            'use_composition': 'False',
        }.items())

    camera_nodes = [
        Node(package='pose_arm', executable='camera_node', output='screen',
             parameters=[{'device_id': ParameterValue(device_id, value_type=int)}],
             condition=IfCondition(use_camera)),
        Node(package='pose_arm', executable='pose_estimator_node', output='screen',
             parameters=[{'arm': ParameterValue(arm, value_type=str),
                          'show_window': ParameterValue(show_window, value_type=bool),
                          'gesture_commands': ParameterValue(gestures, value_type=bool)}],
             condition=IfCondition(use_camera)),
        # Same mapping as the original project; the target is in panda_link0,
        # which now rides on the mobile base.
        Node(package='pose_arm', executable='arm_mapper_node', output='screen',
             parameters=[{'center': [0.45, 0.0, 0.35],
                          'lo': [0.25, -0.35, 0.05],
                          'hi': [0.65, 0.35, 0.55]}],
             condition=IfCondition(use_camera)),
    ]

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(nav_share, 'maps', 'warehouse_gt.yaml'),
                              description='Map YAML (use the one you built with mapping.launch.py)'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(nav_share, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('gui', default_value='true', description='PyBullet window'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='Webcam + MediaPipe arm/hand control'),
        DeclareLaunchArgument('arm', default_value='right', description='Your arm that drives the robot'),
        DeclareLaunchArgument('device_id', default_value='0', description='Webcam index'),
        DeclareLaunchArgument('show_window', default_value='true', description='Camera preview window'),
        DeclareLaunchArgument('gesture_commands', default_value='true',
                              description='Finger-count commands with the free hand'),

        Node(package='warehouse_sim', executable='warehouse_sim_node', output='screen',
             parameters=[{'gui': ParameterValue(gui, value_type=bool)}]),
        # give the simulator a moment to publish TF and /scan before AMCL starts
        TimerAction(period=3.0, actions=[nav2]),
        TimerAction(period=5.0, actions=[
            Node(package='warehouse_nav', executable='mission_manager', output='screen',
                 parameters=[{'stations_file': os.path.join(nav_share, 'config', 'stations.yaml')}]),
        ]),
        *camera_nodes,
        Node(package='rviz2', executable='rviz2', output='log',
             arguments=['-d', os.path.join(bringup_share, 'rviz', 'warehouse.rviz')],
             condition=IfCondition(rviz)),
    ])
