# Manipulator Robot Control Labs (ROS 2)



Laboratory manual companion for the **Manipulator Robot Control** course (Master's in Automation and Industrial Computing - Abdelhamid Ibn Badis University of Mostaganem).



This repository contains the packages for **Labs 1 to 5**:

- `tp1/`: geometric transformations and `tf2`

- `tp2/`: `robot_3r_description`, `robot_3r_fk`, `robot_3r_ik`

- `tp3/`: `robot_3r_diff_kinematics`

- `tp4/`: `ur5_cartesian_control`

- `tp5/`: `robot_3r_dynamic_control`, `robot_3r_dynamics_sim`



> Upstream **Universal Robots** repositories (`Universal_Robots_ROS2_Description`, `Universal_Robots_ROS2_GZ_Simulation`) are not vendored in this repository; they are managed as system dependencies via `apt` / `rosdep`.



---



## Prerequisites



- **ROS 2 Humble** (Ubuntu 22.04 LTS) - or **The Construct Platform** (browser-based environment)

- **Gazebo Fortress** (`ros-humble-ros-gz`) for physics simulations (`ur_simulation_gz`)

- **Internet access** for dependency installation and repository cloning



---



## Installation



1. Create a workspace and clone the repository:



```bash

mkdir -p ~/ros2_ws/src

cd ~/ros2_ws/src

git clone https://github.com/MerAARIZOU/tp-commande-robots-ros2.git tp_ros2

```



2. Install ROS 2 and UR5 dependencies via `apt` / `rosdep`:



```bash

cd ~/ros2_ws/src/tp_ros2

chmod +x scripts/install_deps.sh

./scripts/install_deps.sh humble ~/ros2_ws

```



3. Build and source the workspace:



```bash

cd ~/ros2_ws

colcon build --symlink-install

source install/setup.bash

```



---



## Quick Launch Reference



- **Lab 1 (TF2 / UR5):** `ros2 launch ur_description view_ur.launch.py ur_type:=ur5`

- **Lab 2 (3R FK / IK):** `ros2 launch robot_3r_description display.launch.py`

- **Lab 3 (3R Differential Kinematics):** `ros2 launch robot_3r_diff_kinematics display.launch.py`

- **Lab 4 (UR5 Cartesian Control):** `ros2 launch ur5_cartesian_control ur5_rviz_base.launch.py`

- **Lab 5 (3R Dynamics):** `ros2 launch robot_3r_dynamics_sim sim_3r_dyn.launch.py`



---



## Troubleshooting



- **Package not found:** run `source ~/ros2_ws/install/setup.bash` in the active terminal.

- **Gazebo conflicts:** avoid mixing `ros-humble-ros-gz` with Gazebo Classic packages or unofficial variants.
