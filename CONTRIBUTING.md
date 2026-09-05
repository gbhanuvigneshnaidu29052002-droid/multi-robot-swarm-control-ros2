# Contributing to Multi-Robot Swarm & Dynamic Formation Control System

Thank you for your interest in contributing to the **Multi-Robot Swarm & Dynamic Formation Control System**! We welcome contributions from robotics researchers, multi-agent systems developers, students, and open-source contributors.

Please read through this guide before submitting issues or pull requests.

---

## Code of Conduct

All contributors, maintainers, and community participants are expected to adhere to our [Code of Conduct](CODE_OF_CONDUCT.md). Please report any violations or inappropriate behavior to the project maintainer.

---

## Ways to Contribute

You can contribute in multiple ways across algorithms, simulation, and tooling:

- **Geometric Formations & Shape Synthesis**: Implement new 2D or 3D formation geometries (e.g., Diamond, Hexagon, Column, Wedge), dynamic inter-robot spacing scaling, or scale-invariant formation control.
- **Swarm Dynamics & Flocking**: Refine Reynolds rules (separation, cohesion, alignment) with adaptive weighting, obstacle-aware flocking consensus, or leader-follower topologies.
- **Obstacle Avoidance & APF Optimization**: Enhance Khatib Artificial Potential Fields (APF) with local minima escape strategies (e.g., virtual obstacle displacement, random-walk perturbations, or vortex potential fields).
- **Simulation Worlds & Scenarios**: Design complex Gazebo environments with dynamic obstacles, narrow corridor mazes, or outdoor terrain.
- **RViz & Telemetry Tools**: Add dynamic diagnostics, formation error tracking plots (mean squared distance to slots), or velocity distribution heatmaps.
- **Platform Porting**: Extend support to other mobile robot models (TurtleBot3 Waffle/Waffle Pi, Ackermann steering platforms, quadrotors).

---

## Reporting Issues & Bugs

Before filing a new issue, please search existing [GitHub Issues](https://github.com/gbhanuvigneshnaidu29052002-droid/multi-robot-swarm-control-ros2/issues) to see if it has already been reported or resolved.

When opening a bug report:
1. Use our [Bug Report Template](.github/ISSUE_TEMPLATE/bug_report.md).
2. Specify your hardware & OS environment:
   - OS: Ubuntu 22.04 LTS
   - ROS 2: Humble Hawksbill
   - Gazebo: Gazebo 11 Classic
   - Robot Model: TurtleBot3 Burger (`export TURTLEBOT3_MODEL=burger`)
3. Provide clear steps to reproduce the issue, including launch commands and service calls.
4. Include observed versus expected swarm behavior (e.g., collision event, formation deformation, trajectory crossings).
5. Attach terminal logs, ROS 2 error traces, or RViz/Gazebo screenshots.

---

## Development Workflow

### 1. Fork & Clone Repository
```bash
git clone https://github.com/<your-username>/multi-robot-swarm-control-ros2.git
cd multi-robot-swarm-control-ros2
```

### 2. Create a Feature Branch
```bash
git checkout -b feature/diamond-formation-pattern
# or
git checkout -b fix/apf-local-minima-oscillation
```

### 3. Build & Source Workspace
```bash
# Source ROS 2 Humble
source /opt/ros/humble/setup.bash

# Build with colcon
colcon build --symlink-install
source install/setup.bash
```

### 4. Run Automated Unit & Behavioral Tests
Make sure all unit and trajectory tests pass before submitting changes:
```bash
PYTHONPATH=/opt/ros/humble/local/lib/python3.10/dist-packages:/opt/ros/humble/lib/python3.10/site-packages:src/swarm_control python3 src/swarm_control/test/test_swarm_behaviors.py -v
```

### 5. Multi-Robot Simulation Smoke Tests
Verify simulation behavior across terminals:
```bash
# Terminal 1: Launch Gazebo world with 4 namespaced TurtleBot3 robots
export TURTLEBOT3_MODEL=burger
ros2 launch swarm_control swarm_simulation.launch.py

# Terminal 2: Run the swarm controller node
ros2 run swarm_control swarm_controller_node

# Terminal 3: Launch RViz visualization
rviz2 -d src/swarm_control/rviz/swarm_view.rviz

# Terminal 4: Test formation transitions and navigation
ros2 service call /mode_triangle std_srvs/srv/Empty {}
ros2 service call /mode_square std_srvs/srv/Empty {}
ros2 service call /mode_circle std_srvs/srv/Empty {}
ros2 service call /mode_line std_srvs/srv/Empty {}
ros2 service call /mode_flocking std_srvs/srv/Empty {}
ros2 service call /mode_obstacle_goal std_srvs/srv/Empty {}
```

Verify that:
- Robots smoothly transition into formation slots without deadlocks or collisions.
- Distance-based greedy slot assignment assigns slots without trajectory crossovers.
- Obstacle avoidance repulses robots away from obstacles while maintaining shape attraction.
- Adaptive pacing slows down leader robots when any follower lags behind.

---

## Code Quality Standards

- **Python Style**: Adhere to PEP 8 standards.
- **Node Concurrency**: Ensure thread-safe state access and avoid blocking timer callbacks.
- **Mathematical Formulations**: Document any newly added potential fields or geometry equations in docstrings and the README using KaTeX-compatible syntax.
- **Git Hygiene**: Keep commits atomic and informative. Never commit build directories (`build/`, `install/`, `log/`), Python cache files, or system artifacts.

---

## Submitting a Pull Request

1. Fill out the [Pull Request Template](.github/pull_request_template.md).
2. Ensure `colcon build` compiles cleanly with zero errors and zero warnings.
3. Confirm all unit tests pass (`test_swarm_behaviors.py`).
4. Include a screenshot or recording demonstrating the swarm behavior in Gazebo and RViz2.

Thank you for helping push multi-robot autonomous swarm research forward!
