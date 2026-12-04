# Lab 08: Position-only inverse kinematics

Ubuntu 22.04 / ROS 2 Humble. This package contains its own YouBot model, meshes,
helpers and RViz settings. Copy this folder alone into your workspace's `src/`.
No coursework, other lab, or solution package is needed.

## Student edits

Edit only the regions bounded by `BEGIN/END STUDENT CODE`. Keep the provided
imports, assertions and returns intact. The `helpers` region is optional.

Complete two regions in `src/lab08_task.py`:

- `initial_guess`: assign `self.q0` as a finite real NumPy array of shape `(5,)`.
- `ik_position_only`: assign `q` `(5,)`, nonnegative scalar `err_norm` (metres), and nonnegative integer `steps`.

FK, the geometric Jacobian, markers and JointState publication are provided.
The target is the position of `arm_link_5`, obtained from the supplied target
joint vector. Only position is constrained: the recovered joint angles and
orientation need not equal the original target configuration.
Any method using the supplied imports is acceptable; do not add libraries or imports.
Respect the iteration budget and report the error of the returned joints, including
when the budget is zero or exhausted. Do not modify the caller's initial guess.
The default position tolerance is 0.01 m and the iteration budget is 5000.
An unreachable target may return a nonzero residual; finite output alone does not
prove convergence. The supplied reachable demonstration should meet the tolerance.

In RViz, green indicates the desired position and blue the computed position.
The frames `arm_end_effector_desired` and `arm_end_effector_ik` should have a
relative translation norm no larger than 0.01 m for the supplied demonstration;
their relative orientation is not part of this exercise.

## Build and launch

From your workspace root:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select lab08_task_solution
source install/setup.bash
ros2 launch lab08_task_solution lab08.launch.py
```

With only this package in `src/`, plain `colcon build` also works. Selecting the
package avoids attempting to build unfinished coursework. Rebuild after edits,
source again and restart the launch. The installed Python entry point is `task`.

Unfinished student regions deliberately stop with an error. To view the model first:

```bash
ros2 launch lab08_task_solution lab08.launch.py start_task:=false
```

For operation without windows, add `gui:=false rviz:=false`. Stop with Ctrl+C.
All topics, including TF, are isolated under `/lab08_task_solution` by default.
The `namespace` launch argument can change that prefix.
