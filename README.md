# ROS 2 Teleop Lab

A simulated leader–follower teleoperation project for learning ROS 2 Foxy.

## Install and build

Use Ubuntu 20.04 with [ROS 2 Foxy](https://repo.test.ros2.org/en/foxy/Installation/Ubuntu-Install-Debians.html), Git, colcon, and rosdep. If rosdep has never been initialized on this machine, run `sudo rosdep init` once.

```bash
git clone https://github.com/amir-noohian/ros2-teleop-lab.git
cd ros2-teleop-lab
source /opt/ros/foxy/setup.bash
rosdep update --include-eol-distros
rosdep install --from-paths src --ignore-src --rosdistro foxy -y
colcon build --packages-up-to teleop_nodes
```

## Run

From the repository root, launch both nodes:

```bash
source install/setup.bash
ROS_DOMAIN_ID=42 ros2 launch teleop_nodes teleop.launch.py
```

In a second terminal, from the same directory, enable the follower's force output:

```bash
source install/setup.bash
export ROS_DOMAIN_ID=42
ros2 lifecycle set /follower configure
ros2 lifecycle set /follower activate
```
