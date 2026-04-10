# UR5e Key Control & Motion Interface

A lightweight, purely C++ based ROS 2 package designed to provide real-time kinematics, trajectory interpolation, and keyboard velocity control for a UR5e robot in RViz **without using MoveIt**. 

All kinematics (Forward Kinematics, Inverse Kinematics, and Jacobian calculations) are performed mathematically using the **Kinematics and Dynamics Library (KDL)** and **Eigen**.

## Dependencies

Before compiling, ensure you have standard ROS 2 capabilities and necessary math libraries installed:
```bash
sudo apt-get update
sudo apt-get install ros-$ROS_DISTRO-xacro ros-$ROS_DISTRO-robot-state-publisher ros-$ROS_DISTRO-rviz2
sudo apt-get install ros-$ROS_DISTRO-kdl-parser ros-$ROS_DISTRO-orocos-kdl ros-$ROS_DISTRO-orocos-kdl-vendor
sudo apt-get install libeigen-dev
```

## Packages

The worksapce contains two main packages:
- `ur5e_description`: Contains the URDFs (`xacro`), meshes, and RViz configuration.
- `ur5e_motion`: The core C++ package containing the KDL interface, interpolation nodes, and interactive logic.

## Building the Workspace

Navigate to the workspace root directory, build the packages using `colcon`, and source the setup file:

```bash
cd /home/atharva/workspace/ur5e_key_control
colcon build --symlink-install
source install/setup.bash
```

---

## Running the Code

### Task 1: Basic Motion Interface

This node provides an interactive CLI to move the UR5e iteratively between points. It linearly interpolates positions and uses spherical linear interpolation (SLERP) for Cartesian rotations. Wait for IK solutions to solve seamlessly through numerical Newton-Raphson approximation.

**Terminal 1:** Bring up the robot description, state publisher, and RViz:
```bash
source install/setup.bash
ros2 launch ur5e_motion motion_interface.launch.py
```

**Terminal 2:** Start the interactive motion planner:
```bash
source install/setup.bash
ros2 run ur5e_motion motion_interface_node
```
Follow the on-screen prompts (Press `0` for Joint Space configuration, or `1` for Cartesian Poser control) and enter raw target values.

---

### Task 2: Keyboard-Based Velocity Control

This node gives you raw, real-time keyboard control of the robot's end effector in Cartesian space continuously updated at **500 Hz**. Velocity vectors map through a numerically stable, Damped Least-Squares (DLS) Pseudo-Inverse Jacobian to generate exact Joint Velocities mathematically integrated into paths over time. 

**Terminal 1:** Bring up the robot (if not already running):
```bash
source install/setup.bash
ros2 launch ur5e_motion motion_interface.launch.py
```

**Terminal 2:** Start the velocity control node:
```bash
source install/setup.bash
ros2 run ur5e_motion velocity_control_node
```

**Controls:**
* **Linear Velocity** (m/s)
  * `w` / `s` : +X / -X 
  * `a` / `d` : +Y / -Y
  * `q` / `e` : +Z / -Z
* **Angular Velocity** (rad/s)
  * `u` / `j` : +Roll / -Roll 
  * `i` / `k` : +Pitch / -Pitch
  * `o` / `l` : +Yaw / -Yaw
* **Modifiers**
  * `SPACE` : Emergency halt all movement.
  * `+` / `-` : Scale the linear speed multiplier up/down
  * `[` / `]` : Scale the angular speed multiplier up/down
  * `h` : Print HUD view
  * `Ctrl+C` : Exit

The console will render a HUD showing your current real-time requested Cartesian velocity vector $[v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]$, End-Effector XYZ coordinates, RPY angular values, and manipulability metrics.

---

## Assumptions & Limitations

- **Simulation & Visualization Only**: This package operates purely on a kinematic level for visualization open-loop in RViz. It publishes directly to exactly `/joint_states` and does not perform dynamic simulation or interface with physical robot hardware controllers (e.g., `ros2_control`).
- **Chain Definition**: The underlying kinematic chain is assumed to extract strictly from the `base_link` root frame to the `tool0` tip frame. 
- **No Collision Avoidance**: Self-collision or environmental obstacle collision checking is not implemented. The trajectory is geometrically naïve. 
- **Singularity Handling**: The velocity IK relies on a fixed Damped Least Squares (DLS) mathematical approach to mitigate infinite velocity bounds at singularities, which might still exhibit slight joint jerks around extreme gimbal locks.
- **Control Rate**: State integration explicitly assumes a robust 500 Hz control loop capability from the host system utilizing basic Euler integration to produce deterministic paths.
