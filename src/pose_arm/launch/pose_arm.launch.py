from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    device_id = LaunchConfiguration('device_id')
    arm = LaunchConfiguration('arm')
    gui = LaunchConfiguration('gui')
    show_window = LaunchConfiguration('show_window')

    return LaunchDescription([
        DeclareLaunchArgument('device_id', default_value='0',
                              description='Webcam index (/dev/videoN)'),
        DeclareLaunchArgument('arm', default_value='right',
                              description="Which of YOUR arms to track: right | left"),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the PyBullet window'),
        DeclareLaunchArgument('show_window', default_value='true',
                              description='Show the annotated camera preview'),

        Node(package='pose_arm', executable='camera_node', output='screen',
             parameters=[{'device_id': ParameterValue(device_id, value_type=int)}]),
        Node(package='pose_arm', executable='pose_estimator_node', output='screen',
             parameters=[{'arm': ParameterValue(arm, value_type=str),
                          'show_window': ParameterValue(show_window, value_type=bool)}]),
        Node(package='pose_arm', executable='arm_mapper_node', output='screen'),
        Node(package='pose_arm', executable='panda_sim_node', output='screen',
             parameters=[{'gui': ParameterValue(gui, value_type=bool)}]),
    ])
