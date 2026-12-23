# Dual FR3 on Husky Example

![Dual FR3 Husky simulation](../assets/images/dual_fr3_husky.gif)

The Dual FR3 Husky example demonstrates the mobile manipulator controller interface with two Franka FR3 arms on a differential-drive base (`DriveType::Differential`). The tasks are the two end-effectors.

## Run

```bash
cd examples/python
python3 dyros_robot_controller_example.py --robot_name dual_fr3_husky
```

```bash
cd examples/C++/build
./dyros_robot_controller_example dual_fr3_husky
```

## Modes

| Key | Mode | Description |
| --- | --- | --- |
| `1` | Home | Move the manipulators to a predefined home configuration |
| `2` | QPIK | Move the end-effectors with the whole-body QP inverse kinematics |
| `3` | Gravity Compensation W QPID | Hold the pose with the whole-body QP inverse dynamics (zero desired task acceleration) |
| `4` | Backup CBF | Move the end-effectors with QPID filtered by the backup CBF |

## Settings

| `KinematicParam` | Value |
| --- | --- |
| `type` | `DriveType::Differential` |
| `wheel_radius` | 0.1651 m |
| `base_width` | 0.5708 m |
| `max_lin_speed`, `max_ang_speed` | 1.0 m/s, 1.0 rad/s |
| `max_lin_acc`, `max_ang_acc` | 1.0 m/s², 1.0 rad/s² |

- The task links are `left_fr3_hand_tcp` and `right_fr3_hand_tcp`.
- `JointIndex`: `virtual_start = 0`, `mani_start = 3`, `mobi_start = 17`. `ActuatorIndex`: `mani_start = 0`, `mobi_start = 14`.
- The damping weights of the QP gains have `mani_dof + 3` entries, ordered `[manipulator; v_x, v_y, omega]`.
- The FR3 adds the gravity torque itself. The example calls `setEffortLimitWithoutGravity(true)` and commands the manipulator torque without gravity.

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/dual_fr3_husky_controller.cpp` | C++ controller implementation |
| `examples/C++/include/dual_fr3_husky_controller.hpp` | C++ controller declaration |
| `examples/python/dual_fr3_husky_controller.py` | Python controller implementation |
| `examples/robots/dual_fr3_husky` | Combined mobile manipulator assets and the backup CBF parameter file (`backup_cbf_param.yaml`) |
