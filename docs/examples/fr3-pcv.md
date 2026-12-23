# FR3 on DYROS PCV Example

![FR3 PCV simulation](../assets/images/fr3_pcv.gif)

The FR3 PCV example demonstrates the mobile manipulator controller interface on a powered caster vehicle (`DriveType::Caster`). Each caster wheel has a steering joint and a rolling joint.

## Run

```bash
cd examples/python
python3 dyros_robot_controller_example.py --robot_name fr3_pcv
```

```bash
cd examples/C++/build
./dyros_robot_controller_example fr3_pcv
```

## Modes

| Key | Mode | Description |
| --- | --- | --- |
| `1` | Home | Move the manipulator to a predefined home configuration |
| `2` | QPIK | Move the end-effector with the whole-body QP inverse kinematics |
| `3` | Gravity Compensation W QPID | Hold the pose with the whole-body QP inverse dynamics (zero desired task acceleration) |
| `4` | Backup CBF | Move the end-effector with QPID filtered by the backup CBF |

## Settings

| `KinematicParam` | Value |
| --- | --- |
| `type` | `DriveType::Caster` |
| `wheel_radius` | 0.055 m |
| `wheel_offset` | 0.020 m |
| `base2wheel_positions` | (±0.215, ±0.125) m, ordered front left, front right, rear left, rear right |
| `max_lin_speed`, `max_ang_speed` | 1.0 m/s, 2.0 rad/s |
| `max_lin_acc`, `max_ang_acc` | 3.0 m/s², 6.0 rad/s² |

- The task link is `fr3_hand_tcp`.
- `JointIndex`: `virtual_start = 0`, `mani_start = 3`, `mobi_start = 10`. `ActuatorIndex`: `mani_start = 0`, `mobi_start = 7`.
- The damping weights of the QP gains have `mani_dof + 3` entries, ordered `[manipulator; v_x, v_y, omega]`.
- The FR3 adds the gravity torque itself. The example calls `setEffortLimitWithoutGravity(true)` and commands the manipulator torque without gravity.

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/fr3_pcv_controller.cpp` | C++ controller implementation |
| `examples/C++/include/fr3_pcv_controller.hpp` | C++ controller declaration |
| `examples/python/fr3_pcv_controller.py` | Python controller implementation |
| `examples/robots/fr3_pcv` | Combined mobile manipulator assets and the backup CBF parameter file (`backup_cbf_param.yaml`) |
