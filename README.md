# ros2-r2d2-kinematics-tf2

A modular, mathematically verified ROS 2 Jazzy robot description (`xacro`) and C++ (`rclcpp` + `Eigen3`) Forward Kinematics & TF2 verification package for an R2D2-style robot.

## Architecture

| Package | Description |
| :--- | :--- |
| `r2d2_description` | Modular `.urdf.xacro` robot model (`chassis`, `wheels`, `dome_head`, `utility_arm`) with exact solid-body inertia macros (`inertial_macros.xacro`), RViz2 config, and `display.launch.py`. |
| `r2d2_kinematics` | Pure C++ `Eigen::Isometry3d` $SE(3)$ forward kinematics solver (`fk_solver.hpp`), 50 Hz sinusoidal joint commander & `tf2_ros::Buffer` listener (`kinematics_node.cpp`), and GoogleTest verification suite (`test_fk_against_tf2.cpp`). |

## Forward Kinematics ($SE(3)$)

The end-effector pose of `arm_tip` relative to `base_footprint` is computed by chaining four homogeneous rigid-body transforms:

$$T_{\text{tip}}^{\text{footprint}}(\theta, d) = T_{\text{base}}^{\text{footprint}} \cdot T_{\text{head}}^{\text{base}}(\theta) \cdot T_{\text{arm}}^{\text{head}}(d) \cdot T_{\text{tip}}^{\text{arm}}$$

Where:
* $\theta \in [-\pi, \pi]\text{ rad}$ is the `head_swivel_joint` revolute angle about $+Z$.
* $d \in [0.0, 0.30]\text{ m}$ is the `arm_extension_joint` prismatic displacement along local $+X$.
* Closed-form tip position: $x = (0.38 + d)\cos\theta$, $y = (0.38 + d)\sin\theta$, $z = 0.70\text{ m}$.

## Visualizations

### RViz2 Model & Aligned Coordinate Axes (REP-103)
![RViz2 Coordinate Axes](docs/rviz_axes.png)

### TF2 Transform Tree (`view_frames`)
![TF2 Tree](docs/tf_tree.png)

*(Vector version available at [`docs/tf_tree.pdf`](docs/tf_tree.pdf).)*

## Prerequisites (ROS 2 Jazzy / Ubuntu)

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-tf2-tools \
  ros-jazzy-tf2-eigen \
  libeigen3-dev
