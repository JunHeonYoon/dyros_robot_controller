# Summit XLS Example

![Summit XLS simulation](../assets/images/xls.gif)

The XLS example demonstrates the mobile base interface, `Mobile::RobotData` and `Mobile::RobotController`, on a mecanum-wheel base (`DriveType::Mecanum`). The desired base velocity is given with the keyboard and `VelocityCommand` returns the wheel velocities.

## Run

```bash
cd examples/python
python3 dyros_robot_controller_example.py --robot_name xls
```

```bash
cd examples/C++/build
./dyros_robot_controller_example xls
```

## Modes

| Key | Mode | Description |
| --- | --- | --- |
| `1` | Stop | Command zero wheel velocities |
| `2` | Base Velocity Tracking | Command the wheel velocities of the desired base velocity |

In the `Base Velocity Tracking` mode:

| Key | Desired base velocity |
| --- | --- |
| `↑` / `↓` | \(+v_x\) / \(-v_x\) |
| `←` / `→` | \(+v_y\) / \(-v_y\) |
| `b` / `v` | \(+\omega\) / \(-\omega\) |

## Settings

| `KinematicParam` | Value |
| --- | --- |
| `type` | `DriveType::Mecanum` |
| `wheel_radius` | 0.120 m |
| `base2wheel_positions` | (±0.2225, ±0.2045) m, ordered front left, front right, rear left, rear right |
| `max_lin_speed`, `max_ang_speed` | 1.0 m/s, 2.5 rad/s |
| `max_lin_acc`, `max_ang_acc` | 0.4 m/s², 1.5 rad/s² |

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/xls_controller.cpp` | C++ controller implementation |
| `examples/C++/include/xls_controller.hpp` | C++ controller declaration |
| `examples/python/xls_controller.py` | Python controller implementation |
| `examples/robots/xls` | MuJoCo model of the Summit XLS |
