# 🤖 Multi-Robot Swarm & Dynamic Formation Control System

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue.svg)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-11-orange.svg)](http://gazebosim.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green.svg)](LICENSE)
[![Python](https://img.shields.io/badge/Python-3.10-yellow.svg)](https://www.python.org/)
[![PRs Welcome](https://img.shields.io/badge/PRs-welcome-brightgreen.svg)](CONTRIBUTING.md)
[![Contributor Covenant](https://img.shields.io/badge/Contributor%20Covenant-2.1-4baaaa.svg)](CODE_OF_CONDUCT.md)

A distributed multi-agent swarm robotics and dynamic formation control framework developed for **TurtleBot3** differential-drive mobile robots in **ROS 2 (Humble)** and **Gazebo**.

The platform combines **Reynolds Flocking Rules**, **Khatib Artificial Potential Fields (APF)**, **Proximity-Based Greedy Slot Allocation**, **Goal-Oriented Shape Motion**, and **Smart Adaptive Pacing & Containment** to achieve autonomous formation generation, dynamic shape morphing, role switching, waypoint navigation, and continuous reactive obstacle avoidance.

---

## 📸 Simulation & Telemetry Showcase

| **Line Formation (Gazebo)** | **Triangle (Vee) Formation (Gazebo)** |
| :---: | :---: |
| ![Line Formation](docs/images/gazebo_line_formation.png) | ![Triangle Formation](docs/images/gazebo_triangle_formation.png) |

| **Obstacle Avoidance (Gazebo)** | **Live 3D RViz Telemetry & Slot Vectors** |
| :---: | :---: |
| ![Obstacle Avoidance](docs/images/gazebo_obstacle_avoidance.png) | ![RViz Visualizations](docs/images/rviz_telemetry_visualizations.png) |

---

## 🌟 Key Features & Capabilities

- **Goal-Oriented Formation Navigation**: Formations (**Line**, **Triangle/Vee**, **Square**, **Circle**) actively translate and orient towards target waypoints published in RViz (`/goal_pose`), maintaining structural shape integrity while in motion.
- **Smart Anti-Separation & Containment Engine**: Monitored dispersion ($d_{\text{max}}$) dynamically scales down the velocity of leading robots ($\gamma_{\text{pace}}$) to wait for stragglers. Separated agents receive high-priority global containment pull vectors ($\mathbf{v}_{\text{contain}}$), guaranteeing zero out-of-range loss.
- **Continuous Obstacle Avoidance**: Khatib Artificial Potential Fields (APF) active across **all operational profiles** using 360° 2D LiDAR range data (`sensor_msgs/msg/LaserScan`).
- **Reynolds Flocking Behaviors**: Distributed separation, velocity alignment, and centroid cohesion for natural swarm dynamics.
- **Optimized Role & Slot Assignment**: Greedy minimum-Euclidean-distance assignment matrix to eliminate trajectory crossings and minimize travel energy.
- **Decentralized Differential Drive Kinematics**: Heading-aligned linear/angular velocity mapping ensuring smooth vehicle motion.
- **Live 3D Telemetry & Visualizations**: Dynamic RViz2 markers rendering centroid spheres, target destination poles, formation slot cubes, ID labels, heading arrows, assignment vectors, and color-coded LiDAR scans.

---

## 🧠 System Logic & Control Architecture

### 1. Goal-Oriented Formation Synthesis Engine
Unlike basic static formations, this controller dynamically calculates formation slots centered around the target destination $(x_{\text{goal}}, y_{\text{goal}})$ published on `/goal_pose`.

The formation heading angle $\theta_{\text{form}}$ is computed dynamically along the path vector from the current swarm centroid $\mathbf{p}_{\text{center}}$ to the goal:

$$\theta_{\text{form}} = \text{atan2}\left(y_{\text{goal}} - y_{\text{center}}, \, x_{\text{goal}} - x_{\text{center}}\right)$$

#### Geometric Vertices Formulations:
For $N$ robots with heading $\theta$, slot offsets are calculated as:

- **Line Formation ($M=2$)**:

$$\mathbf{S}_i = \begin{bmatrix} x_{\text{goal}} - o_i \sin(\theta) \\ y_{\text{goal}} + o_i \cos(\theta) \end{bmatrix}, \quad o_i = \left(i - \frac{N-1}{2}\right) \cdot d_{\text{spacing}}$$

- **Triangle/Vee Formation ($M=3$)**:
  Leader slot at apex $(1.2\cos\theta, 1.2\sin\theta)$, wing slots at $(-0.6\cos\theta \mp 0.9\sin\theta, -0.6\sin\theta \pm 0.9\cos\theta)$, and tail slot at $(-1.2\cos\theta, -1.2\sin\theta)$.

- **Square Formation ($M=4$)**:

$$\mathbf{S}_i = \begin{bmatrix} x_{\text{goal}} + dx_i \cos(\theta) - dy_i \sin(\theta) \\ y_{\text{goal}} + dx_i \sin(\theta) + dy_i \cos(\theta) \end{bmatrix}, \quad (dx_i, dy_i) \in \{(-d,-d), (d,-d), (d,d), (-d,d)\}$$

- **Circle Formation ($M=5$)**:

$$\mathbf{S}_i = \begin{bmatrix} x_{\text{goal}} + R \cos\left(\theta + \frac{2\pi i}{N}\right) \\ y_{\text{goal}} + R \sin\left(\theta + \frac{2\pi i}{N}\right) \end{bmatrix}$$

---

### 2. Smart Anti-Separation & Adaptive Pacing Engine
To ensure the swarm acts intelligently and **never loses an agent or moves out of range**, a 2-stage dynamic containment mechanism runs at 20Hz:

1. **Swarm Dispersion Monitoring**:
   Calculates the maximum distance of any robot to the centroid:

$$d_{\text{max}} = \max_{i \in \{1..N\}} \|\mathbf{p}_i - \mathbf{p}_{\text{center}}\|$$

2. **Adaptive Pacing Factor ($\gamma_{\text{pace}}$)**:
   If $d_{\text{max}} > 2.0\text{ m}$ (a robot is lagging behind due to obstacles or distance), leading robots scale down their forward speed:

$$\gamma_{\text{pace}} = \max\left(0.25, \, 1.0 - \frac{d_{\text{max}} - 2.0}{2.0}\right)$$

   Leading robots slow down to wait for stragglers, while stragglers maintain full velocity to rejoin the formation.

3. **Global Containment Vector ($\mathbf{v}_{\text{contain}}$)**:
   If any agent drifts beyond $d_{\text{range}} = 2.2\text{ m}$ from the swarm centroid, an emergency containment pull vector activates:

$$\mathbf{v}_{\text{contain}} = \frac{\mathbf{p}_{\text{center}} - \mathbf{p}_i}{\|\mathbf{p}_{\text{center}} - \mathbf{p}_i\|}, \quad w_{\text{contain}} = 3.0$$

   This guarantees that no robot ever disconnects from the swarm interaction radius.

---

### 3. Continuous Khatib Potential Field Obstacle Avoidance
Obstacle avoidance is **continuously active across ALL modes**. LiDAR range points $r(\theta)$ within trigger threshold $d_{\text{obs}} = 0.55\text{ m}$ generate repulsive vectors:

$$\mathbf{v}_{\text{obs}} = \sum_{r < d_{\text{obs}}} \left( \frac{1}{r} - \frac{1}{d_{\text{obs}}} \right) \frac{1}{r^2} \begin{bmatrix} -\cos(\theta_i + \theta) \\ -\sin(\theta_i + \theta) \end{bmatrix}$$

- **Ray Density Normalization**: Scans with multiple trigger rays are density-normalized to prevent force magnitude explosions.
- **Shape Restoration**: Goal slot attraction $\mathbf{v}_{\text{goal}}$ remains active alongside $\mathbf{v}_{\text{obs}}$, ensuring that once an obstacle is passed, robots smoothly return to their assigned shape slots.

---

### 4. Total Potential Vector & Differential Drive Control
The net force vector for agent $i$ is synthesized as:

$$\mathbf{v}_{\text{total}} = w_s \mathbf{v}_{\text{sep}} + w_a \mathbf{v}_{\text{alg}} + w_c \mathbf{v}_{\text{coh}} + w_g \mathbf{v}_{\text{goal}} + w_o \mathbf{v}_{\text{obs}} + w_{\text{contain}} \mathbf{v}_{\text{contain}}$$

#### Heading Error & Kinematic Velocity Mapping:
Desired heading angle $\psi_d = \text{atan2}(v_{\text{total}, y}, v_{\text{total}, x})$ generates heading error $e_{\psi} = \text{atan2}(\sin(\psi_d - \theta_i), \cos(\psi_d - \theta_i))$.

$$\begin{cases} 
v_x = 0.02, \quad \omega_z = 1.0 \cdot \text{sgn}(e_{\psi}) & \text{if } |e_{\psi}| > 0.65 \text{ rad} \\
v_x = \min(0.16, 0.4 \|\mathbf{v}_{\text{total}}\| \cos(e_{\psi})) \cdot \gamma_{\text{pace}}, \quad \omega_z = 1.3 e_{\psi} & \text{otherwise}
\end{cases}$$

---

## 📂 Repository Structure

```
swarmg_ws/
├── docs/
│   └── images/
│       ├── gazebo_line_formation.png        # Gazebo line formation capture
│       ├── gazebo_triangle_formation.png    # Gazebo triangle formation capture
│       ├── gazebo_obstacle_avoidance.png    # Gazebo reactive obstacle avoidance capture
│       └── rviz_telemetry_visualizations.png # RViz dynamic 3D telemetry capture
├── src/
│   └── swarm_control/
│       ├── launch/
│       │   └── swarm_simulation.launch.py   # Spawns Gazebo world, 4 TB3 robots, static TFs
│       ├── resource/
│       │   └── swarm_control
│       ├── rviz/
│       │   └── swarm_view.rviz              # Telemetry & 3D marker configuration
│       ├── swarm_control/
│       │   ├── __init__.py
│       │   ├── swarm_controller_node        # Executable binary entrypoint wrapper
│       │   └── swarm_controller_node.py     # 20Hz Synchronous swarm optimization controller
│       ├── test/
│       │   └── test_swarm_behaviors.py      # Automated behavior & trajectory test suite (13 tests)
│       ├── worlds/
│       │   └── swarm_obstacle.world         # Gazebo simulation testing arena
│       ├── package.xml
│       └── setup.py
├── .gitignore
├── LICENSE
├── README.md
└── swarmg commands                          # Step-by-step terminal cheat-sheet
```

---

## 🚀 Installation & Setup

### Prerequisites
- **OS**: Ubuntu 22.04 LTS
- **ROS 2**: Humble Hawksbill
- **Gazebo**: Gazebo 11 (`gazebo_ros_pkgs`)
- **TurtleBot3 Packages**:
  ```bash
  sudo apt update
  sudo apt install -y ros-humble-turtlebot3-gazebo ros-humble-turtlebot3-msgs ros-humble-tf2-ros
  ```

### Build the Workspace
```bash
cd ~/swarmg_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select swarm_control
source install/setup.bash
```

---

## 🎮 Execution Guide

Open **4 separate terminals** and run:

### **Terminal 1: Launch Gazebo Simulation Arena**
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
export TURTLEBOT3_MODEL=burger
ros2 launch swarm_control swarm_simulation.launch.py
```

### **Terminal 2: Launch Swarm Controller Node**
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
ros2 run swarm_control swarm_controller_node
```

### **Terminal 3: Launch RViz2 Telemetry Viewer**
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
rviz2 -d src/swarm_control/rviz/swarm_view.rviz
```

### 🕹️ **Terminal 4: Interactive Mission Commands & Formations**

#### **Task 1: Dynamic Formation Morphing**

- **Triangle (Vee) Formation (Mode 3)**:
  ```bash
  ros2 service call /mode_triangle std_srvs/srv/Empty {}
  ```
- **Line Formation (Mode 2)**:
  ```bash
  ros2 service call /mode_line std_srvs/srv/Empty {}
  ```
- **Square Formation (Mode 4)**:
  ```bash
  ros2 service call /mode_square std_srvs/srv/Empty {}
  ```
- **Circle Formation (Mode 5)**:
  ```bash
  ros2 service call /mode_circle std_srvs/srv/Empty {}
  ```
- **Free Flocking Mode (Mode 1)**:
  ```bash
  ros2 service call /mode_flocking std_srvs/srv/Empty {}
  ```

#### **Task 2: Obstacle-Aware Navigation & Goal Tracking**

- **Enable Obstacle-Aware Navigation (Mode 7)**:
  ```bash
  ros2 service call /mode_obstacle_goal std_srvs/srv/Empty {}
  ```
- **Publish a Navigation Goal**:
  ```bash
  ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{header: {stamp: {sec: 0, nanosec: 0}, frame_id: 'map'}, pose: {position: {x: 5.0, y: 4.0, z: 0.0}, orientation: {w: 1.0}}}"
  ```

---

## 🧪 Automated Testing

Run the comprehensive unit & trajectory behavior tests (13 automated tests):
```bash
source /opt/ros/humble/setup.bash
cd ~/swarmg_ws
source install/setup.bash
python3 src/swarm_control/test/test_swarm_behaviors.py -v
```

---

## 📊 Services and Topics Summary

| Topic / Service | Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/{rid}/odom` | `nav_msgs/msg/Odometry` | Sub | Real-time position & heading for each robot |
| `/{rid}/scan` | `sensor_msgs/msg/LaserScan` | Sub | 360° LiDAR range data for APF obstacle avoidance |
| `/{rid}/cmd_vel` | `geometry_msgs/msg/Twist` | Pub | Kinematic velocity commands per robot |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Sub | Swarm target coordinate destination |
| `/swarm_visualizations` | `visualization_msgs/msg/MarkerArray` | Pub | RViz markers for centroid, slots, slots-links, IDs, heading arrows |
| `/mode_line` | `std_srvs/srv/Empty` | Srv | Trigger Line formation |
| `/mode_triangle` | `std_srvs/srv/Empty` | Srv | Trigger Triangle formation |
| `/mode_square` | `std_srvs/srv/Empty` | Srv | Trigger Square formation |
| `/mode_circle` | `std_srvs/srv/Empty` | Srv | Trigger Circle formation |
| `/mode_flocking` | `std_srvs/srv/Empty` | Srv | Trigger Reynolds flocking |
| `/mode_obstacle_goal` | `std_srvs/srv/Empty` | Srv | Trigger obstacle-aware APF goal navigation |

---

## 🤝 Contributing & Community

Contributions, algorithms enhancements, and bug reports are welcome!
- Review our [Contributing Guidelines](CONTRIBUTING.md) for branch workflow, testing steps, and PR expectations.
- Adhere to the [Code of Conduct](CODE_OF_CONDUCT.md) in all project interactions.
- Report any security considerations responsibly through our [Security Policy](SECURITY.md).

---

## 📜 License
This project is licensed under the Apache-2.0 License - see the [LICENSE](LICENSE) file for details.
