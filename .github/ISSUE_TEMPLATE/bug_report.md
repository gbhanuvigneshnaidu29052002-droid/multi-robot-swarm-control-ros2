---
name: Bug Report
about: Report an issue in swarm formation, robot collision, trajectory crossing, or ROS 2 node behavior
title: "[BUG] "
labels: ["bug"]
assignees: ""
---

## Description
A clear and concise description of the bug.

## Steps to Reproduce
1. In Terminal 1: `export TURTLEBOT3_MODEL=burger && ros2 launch swarm_control swarm_simulation.launch.py`
2. In Terminal 2: `ros2 run swarm_control swarm_controller_node`
3. In Terminal 3: `ros2 service call /mode_<mode_name> std_srvs/srv/Empty {}`
4. In Terminal 4: Publish goal pose or observe swarm behavior...
5. Notice unexpected behavior.

## Expected Behavior
What was expected to happen (e.g., robots arrange into a symmetric square formation without crossing paths).

## Actual Behavior
What actually happened (e.g., robot1 collided with robot2, or robot3 drifted out of range).

## Console Logs & Stack Traces
```text
Paste terminal logs or error traces here
```

## Visual Evidence / Telemetry
Attach Gazebo simulation screenshots or RViz marker snapshots illustrating the issue.

## Environment Details
- **OS**: Ubuntu 22.04 LTS
- **ROS 2 Distribution**: Humble Hawksbill
- **Gazebo**: Gazebo 11 Classic
- **Robot Model**: TurtleBot3 Burger
- **Python Version**: 3.10.x

## Additional Context
Add any other context about the problem here (e.g., custom goal coordinate, modified gains).
