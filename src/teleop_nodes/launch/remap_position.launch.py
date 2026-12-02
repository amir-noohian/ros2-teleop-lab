from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    position_remap = [("leader/position", "motion_command")]

    return LaunchDescription([
        Node(
            package="teleop_nodes",
            executable="leader",
            remappings=position_remap,
            output="screen",
        ),
        Node(
            package="teleop_nodes",
            executable="follower",
            remappings=position_remap,
            output="screen",
        ),
    ])
