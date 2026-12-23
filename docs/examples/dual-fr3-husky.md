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
| `2` | QPIK | Compute whole-body mobile manipulator velocity commands |
| `3` | Gravity Compensation W QPID | Compute torque-level compensation through QPID |

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/dual_fr3_husky_controller.cpp` | C++ controller implementation |
| `examples/C++/include/dual_fr3_husky_controller.hpp` | C++ controller declaration |
| `examples/python/dual_fr3_husky_controller.py` | Python controller implementation |
| `examples/robots/dual_fr3_husky` | Combined mobile manipulator assets |
