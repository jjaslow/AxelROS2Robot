from launch import LaunchDescription
from launch_ros.actions import Node


# MUST be this name
def generate_launch_description():
    """Launch multiple nodes"""

    # create a launch description
    ld = LaunchDescription()
    nodes = []

    nodes.append(
        Node(package="my_py_pkg", executable="block_detector", output="screen")
    )

    nodes.append(
        Node(package="my_py_pkg", executable="distance_estimator", output="screen")
    )

    nodes.append(
        Node(
            package="my_py_pkg",
            executable="move_robot",
            output="screen",
            parameters=[
                {
                    "block_width_inches": 1.0,
                }
            ],
        )
    )

    # add nodes to launch description
    for node in nodes:
        ld.add_action(node)

    return ld
