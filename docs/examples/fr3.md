# Franka FR3 Example

![FR3 simulation](../assets/images/fr3.gif)

The FR3 example demonstrates manipulator control through the `Manipulator::RobotController` interface.

## Run

```bash
cd examples/python
python3 dyros_robot_controller_example.py --robot_name fr3
```

```bash
cd examples/C++/build
./dyros_robot_controller_example fr3
```

## Modes

| Key | Mode | Description |
| --- | --- | --- |
| `1` | Home | Move to a predefined joint-space configuration |
| `2` | QPIK | Move the end-effector with QP inverse kinematics |
| `3` | Gravity Compensation | Apply gravity compensation torques |
| `4` | Gravity Compensation W QPID | Hold the pose with the QP inverse dynamics (zero desired task acceleration) |
| `5` | Backup CBF | Move the end-effector with QPID filtered by the backup CBF |

## Settings

- The task link is `fr3_link8`.
- The FR3 adds the gravity torque itself. The example calls `setEffortLimitWithoutGravity(true)`, so the effort limits apply to the torque without gravity, and it commands the torque without gravity, \(\tau - g(q)\).

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/fr3_controller.cpp` | C++ controller implementation |
| `examples/C++/include/fr3_controller.hpp` | C++ controller declaration |
| `examples/python/fr3_controller.py` | Python controller implementation |
| `examples/robots/fr3` | FR3 model assets and the backup CBF parameter file (`backup_cbf_param.yaml`) |
