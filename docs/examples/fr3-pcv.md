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
| `2` | QPIK | Compute whole-body mobile manipulator velocity commands |
| `3` | Gravity Compensation W QPID | Compute torque-level compensation through QPID |

## Files

| File | Purpose |
| --- | --- |
| `examples/C++/src/fr3_pcv_controller.cpp` | C++ controller implementation |
| `examples/C++/include/fr3_pcv_controller.hpp` | C++ controller declaration |
| `examples/python/fr3_pcv_controller.py` | Python controller implementation |
| `examples/robots/fr3_pcv` | Combined mobile manipulator assets |
