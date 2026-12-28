from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    start_camera_arg = DeclareLaunchArgument(
        "start_camera",
        default_value="false",
        description="Start the physical camera on Axel via SSH",
    )

    camera = ExecuteProcess(
        cmd=[
            "ssh",
            "-tt",
            "-o",
            "BatchMode=yes",
            "axel",
            (
                "source /opt/ros/humble/setup.bash && "
                "source /home/jetson/yahboomcar_ws/install/setup.bash && "
                "export ROS_DOMAIN_ID=30 && "
                "exec ros2 launch orbbec_camera dabai_dcw2.launch.py"
            ),
        ],
        condition=IfCondition(LaunchConfiguration("start_camera")),
        output="screen",
    )

    return LaunchDescription(
        [
            start_camera_arg,
            camera,
            Node(
                package="my_py_pkg",
                executable="block_detector",
                output="screen",
            ),
            Node(
                package="my_py_pkg",
                executable="distance_estimator",
                output="screen",
                parameters=[{"block_width_inches": 1.0}],
            ),
            Node(
                package="my_py_pkg",
                executable="move_robot",
                output="screen",
            ),
            Node(
                package="my_py_pkg",
                executable="arm_controller",
                output="screen",
            ),
            Node(
                package="my_py_pkg",
                executable="color_picker",
                output="screen",
            ),
        ]
    )
