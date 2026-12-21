
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    SetEnvironmentVariable
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from axel_simulation.generate_simulation_urdf import (
    generate_simulation_urdf
)


def generate_launch_description():

    # Launch arguments
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 visualization'
    )

    # Our simulation package
    simulation_path = Path(
        get_package_share_directory('axel_simulation')
    )

    # Yahboom model package (provides meshes)
    model_package_path = Path(
        get_package_share_directory('M3Pro')
    )

    # Original, unmodified Yahboom URDF
    source_urdf = Path.home() / (
        'yahboom_reference/M3Pro/urdf/M3Pro.urdf'
    )

    # Generate our customized robot description
    robot_description = generate_simulation_urdf(
        source_urdf,
        simulation_path
    )

    # Write generated URDF for Gazebo
    urdf_path = Path('/tmp/axel_generated.urdf')

    urdf_path.write_text(
        robot_description,
        encoding='utf-8'
    )

    # Configure Gazebo model discovery
    model_path = str(model_package_path.parent)

    existing_model_path = os.environ.get(
        'GAZEBO_MODEL_PATH', ''
    )

    # Start Gazebo
    gazebo = ExecuteProcess(
        cmd=[
            'gazebo',
            '--verbose',
            '-u',
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so'
        ],
        output='screen'
    )

    # Spawn Axel in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-entity', 'Axel',
            '-file', str(urdf_path),
            '-x', '0',
            '-y', '0',
            '-z', '0.1'
        ],
        output='screen'
    )

    # Publish robot description and TF transformations
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    # Yahboom LiDAR merger configuration
    laser_merge_config = os.path.join(
        get_package_share_directory('ira_laser_tools'),
        'config',
        'laserscan_merge.yaml'
    )

    # Merge both LiDAR scans
    laser_merger = Node(
        package='ira_laser_tools',
        executable='laserscan_multi_merger',
        name='laserscan_multi_merger',
        parameters=[
            laser_merge_config,
            {'use_sim_time': True}
        ],
        output='screen'
    )

    # Filter robot body detections
    laser_filter = Node(
        package='yahboom_laser_filter',
        executable='laser_filter_node',
        parameters=[{
            'use_sim_time': True,
            'angle_min': -180.0,
            'angle_max': 180.0
        }],
        output='screen'
    )

    # RViz2 configuration
    rviz_config = simulation_path / 'rviz' / 'simulation.rviz'

    # Start RViz2 if enabled
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=[
            '-d', str(rviz_config)
        ],
        parameters=[{
            'use_sim_time': True
        }],
        condition=IfCondition(
            LaunchConfiguration('rviz')
        ),
        output='screen'
    )

    return LaunchDescription([
        rviz_arg,

        SetEnvironmentVariable(
            'ROS_DOMAIN_ID', '31'
        ),

        SetEnvironmentVariable(
            'GAZEBO_MODEL_PATH',
            os.pathsep.join(
                filter(None, [
                    model_path,
                    existing_model_path
                ])
            )
        ),

        gazebo,
        robot_state_publisher,
        spawn_robot,
        laser_merger,
        laser_filter,
        rviz
    ])
