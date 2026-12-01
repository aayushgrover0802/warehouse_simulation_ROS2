"""No camera, no MediaPipe: a synthetic arm drives the simulated Panda."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='pose_arm', executable='fake_keypoints_node', output='screen'),
        Node(package='pose_arm', executable='arm_mapper_node', output='screen'),
        Node(package='pose_arm', executable='panda_sim_node', output='screen'),
    ])
