from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    nodes = []
    for namespace in ("pair_a", "pair_b"):
        for executable in ("leader", "follower"):
            nodes.append(Node(
                package="teleop_nodes",
                executable=executable,
                namespace=namespace,
                output="screen",
            ))
    return LaunchDescription(nodes)