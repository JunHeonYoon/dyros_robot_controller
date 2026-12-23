# FR3 on Summit XLS Example

![FR3 XLS simulation](../assets/images/fr3_xls.gif)

The FR3 XLS example demonstrates the mobile manipulator controller interface on a mecanum-wheel base (`DriveType::Mecanum`). It optimizes the whole-body motion and returns separate wheel and manipulator commands.

## Run

```bash
cd examples/python
python3 dyros_robot_controller_example.py --robot_name fr3_xls
```

```bash
cd examples/C++/build
./dyros_robot_controller_example fr3_xls
```

## Modes

| Key | Mode | Description |
| --- | --- | --- |
| `1` | Home | Move the manipulator to a predefined home configuration |
| `2` | QPIK | Move the end-effector with the whole-body QP inverse kinematics |
| `3` | Gravity Compensation W QPID | Hold the pose with the whole-body QP inverse dynamics (zero desired task acceleration) |
| `4` | Backup CBF | Move the end-effector with QPID filtered by the backup CBF |

## Output Commands

The whole-body controllers return one vector for the wheels and one for the manipulator:

| Controller | Wheels | Manipulator |
| --- | --- | --- |
| QPIK | wheel velocities | joint velocities |
| QPID | wheel accelerations | joint torques |

```python
success, qdot_mobile_desired, qdot_mani_desired = robot_controller.QPIK_cubic(
    link_task_data,
    duration,
)
```

The wheels of the example are velocity-controlled: in the QPID mode the example integrates the wheel accelerations over one control period and commands the resulting wheel velocities.

## Settings

| `KinematicParam` | Value |
| --- | --- |
| `type` | `DriveType::Mecanum` |
| `wheel_radius` | 0.120 m |
| `base2wheel_positions` | (±0.2225, ±0.2045) m, ordered front left, front right, rear left, rear right |
| `max_lin_speed`, `max_ang_speed` | 1.0 m/s, 2.5 rad/s |
| `max_lin_acc`, `max_ang_acc` | 0.4 m/s², 1.5 rad/s² |

- The task link is `fr3_hand_tcp`.
- `JointIndex`: `virtual_start = 0`, `mani_start = 3`, `mobi_start = 10`. `ActuatorIndex`: `mani_start = 0`, `mobi_start = 7`.
- The damping weights of the QP gains have `mani_dof + 3` entries, ordered `[manipulator; v_x, v_y, omega]`.
- The FR3 adds the gravity torque itself. The example calls `setEffortLimitWithoutGravity(true)` and commands the manipulator torque without gravity.

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/fr3_xls_controller.cpp` | C++ controller implementation |
| `examples/C++/include/fr3_xls_controller.hpp` | C++ controller declaration |
| `examples/python/fr3_xls_controller.py` | Python controller implementation |
| `examples/robots/fr3_xls` | Combined mobile manipulator assets and the backup CBF parameter file (`backup_cbf_param.yaml`) |
