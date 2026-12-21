# Axel ROS2 Robot

ROS2 application development and Gazebo simulation infrastructure for Axel, a Yahboom ROSMASTER M3 Pro robot.

## Development environment

| Component | Configuration |
|---|---|
| Physical robot | Yahboom ROSMASTER M3 Pro |
| Robot computer | NVIDIA Jetson Orin NX |
| Development environment | Ubuntu 22.04 on VMware |
| ROS2 distribution | Humble |
| Simulation | Gazebo Classic 11 |
| Visualization | RViz2 |
| Physical ROS domain | 30 |
| Simulation ROS domain | 31 |

## Workspace architecture

```text
~/ros2_ws/
    Yahboom interfaces and LiDAR processing

~/yahboom_reference/
    Original manufacturer reference files

~/yahboom_model_ws/
    Installed robot description and meshes

~/my_robot_ws/
    Git-controlled development workspace
    src/
        my_robot_control/
        axel_simulation/
```

## Simulation package

```text
axel_simulation/
├── axel_simulation/
│   └── generate_simulation_urdf.py
├── config/
│   └── collisions.yaml
├── launch/
│   └── simulation.launch.py
├── rviz/
│   ├── robot_model.rviz
│   └── simulation.rviz
├── urdf/plugins/
│   ├── dual_lidar.xml
│   └── planar_drive.xml
├── package.xml
└── setup.py
```

## External dependencies

The simulation requires the following locally installed Yahboom resources:

- M3Pro robot description package and STL meshes
- Original M3Pro.urdf under ~/yahboom_reference/M3Pro/urdf/
- ira_laser_tools
- yahboom_laser_filter

Original manufacturer assets are maintained separately from this repository.

## Workspace setup

Source the workspaces in the following order:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/yahboom_model_ws/install/setup.bash
source ~/my_robot_ws/install/setup.bash

export ROS_DOMAIN_ID=31
```

The VMware development environment defaults to domain 31 to isolate simulation traffic from the physical robot.

## Build

```bash
cd ~/my_robot_ws
colcon build --symlink-install
source install/setup.bash
```

## Launch simulation

Start Gazebo and RViz2:

```bash
ros2 launch axel_simulation simulation.launch.py
```

Start without RViz2:

```bash
ros2 launch axel_simulation simulation.launch.py rviz:=false
```

Gazebo intentionally starts paused. Press Play to enable physics and sensor updates.

## Robot movement

Move forward:

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist \
    "{linear: {x: 0.2}}"
```

Stop the publisher with Ctrl+C, then stop the robot:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

Always verify ROS_DOMAIN_ID before publishing movement commands.

## ROS2 interfaces

| Topic | Purpose |
|---|---|
| /cmd_vel | Robot movement |
| /odom | Odometry |
| /scan0 | Rear-left LiDAR |
| /scan1 | Front-right LiDAR |
| /scan_multi | Combined LiDAR scan |
| /merged_cloud | Combined point cloud |
| /scan | Filtered LiDAR scan |
| /tf | Dynamic transforms |
| /tf_static | Static transforms |
| /robot_description | Robot URDF |
| /clock | Simulation time |

## Visualization

simulation.rviz provides top-down LiDAR and obstacle visualization.

robot_model.rviz provides 3D robot model visualization.

To open the robot model configuration:

```bash
rviz2 -d "$(ros2 pkg prefix axel_simulation)/share/axel_simulation/rviz/robot_model.rviz" \
    --ros-args -p use_sim_time:=true
```

## URDF generation

The simulation launch file automatically generates /tmp/axel_generated.urdf using the original Yahboom URDF and our custom configurations.

The generated model includes:

- Simplified collision geometry
- Continuous wheel joints
- Planar omnidirectional movement
- Odometry publishing
- Dual simulated LiDAR sensors

The generated URDF is not committed to Git.

## Current limitations and roadmap

- Full 360-degree LiDAR coverage verification
- Collision geometry refinement
- Residual LiDAR self-detections
- Reusable Gazebo test worlds
- IMU simulation
- Camera simulation
- Joint state feedback
- Robotic arm and gripper control
- MoveIt2 integration
- Autonomous navigation and obstacle avoidance
- Full physical and simulated robot interface parity

Movement currently uses a planar movement plugin rather than full mecanum wheel dynamics.