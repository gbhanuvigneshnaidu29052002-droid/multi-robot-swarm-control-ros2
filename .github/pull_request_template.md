## Summary

Please provide a concise description of the changes proposed in this Pull Request and the issue or enhancement it addresses.

Fixes # (issue)

---

## Type of Change

- [ ] **Bug fix** (non-breaking change resolving an unexpected behavior or crash)
- [ ] **New formation / behavior** (new geometric formation, flocking variant, or motion profile)
- [ ] **Obstacle avoidance / APF enhancement** (potential field tuning, local minima handling)
- [ ] **Simulation / World update** (new Gazebo obstacles, lighting, or world models)
- [ ] **RViz / Visualization update** (new markers, telemetry arrows, or diagnostics)
- [ ] **Documentation / Tests** (README updates, math equation corrections, new unit tests)

---

## Testing & Verification

Please confirm the following validation steps have been executed:

- [ ] Sourced ROS 2 Humble environment: `source /opt/ros/humble/setup.bash`
- [ ] Clean workspace build: `colcon build --symlink-install` (0 errors, 0 warnings)
- [ ] Automated tests pass: `PYTHONPATH=src/swarm_control python3 src/swarm_control/test/test_swarm_behaviors.py` (13/13 OK)
- [ ] Gazebo simulation launched: `ros2 launch swarm_control swarm_simulation.launch.py`
- [ ] Swarm controller executed: `ros2 run swarm_control swarm_controller_node`
- [ ] Verified mode transitions: Tested `/mode_triangle`, `/mode_square`, `/mode_circle`, `/mode_line`, `/mode_flocking`, `/mode_obstacle_goal`
- [ ] Verified anti-separation pacing: Straggling robots speed up while leaders throttle back ($\gamma_{\text{pace}}$)
- [ ] RViz telemetry markers visualized cleanly in `swarm_view.rviz`

---

## Checklist

- [ ] My code conforms to PEP 8 standards.
- [ ] Mathematical equations and logic are documented with clear comments and KaTeX syntax.
- [ ] No temporary files, build caches (`build/`, `install/`, `log/`), or system artifacts are committed.
- [ ] Existing functionality remains backward-compatible with the standard TurtleBot3 Burger model.
