from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package="teleop_nodes", executable="leader", output="screen"),
        Node(package="teleop_nodes", executable="follower", output="screen"),
    ])