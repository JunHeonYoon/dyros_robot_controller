# Examples Overview

The `examples` directory contains C++ and Python examples that run in the MuJoCo simulation. See [Build and Run](../getting-started/build-and-run.md) for the requirements, the build of the C++ examples and the run commands.

## Robots

| Name | Robot | Base | Wheel joints | Task link |
| --- | --- | --- | --- | --- |
| [`fr3`](fr3.md) | Franka FR3 with hand | fixed | — | `fr3_link8` |
| [`xls`](xls.md) | Summit XL Steel | mecanum | 4 | — |
| [`fr3_xls`](fr3-xls.md) | FR3 on the Summit XL Steel | mecanum | 4 | `fr3_hand_tcp` |
| [`fr3_pcv`](fr3-pcv.md) | FR3 on the DYROS PCV | caster | 8 (steering and rolling joint of 4 wheels) | `fr3_hand_tcp` |
| [`dual_fr3_husky`](dual-fr3-husky.md) | Two FR3 on the Clearpath Husky | differential | 2 | `left_fr3_hand_tcp`, `right_fr3_hand_tcp` |

The name is the argument of the C++ example and of `--robot_name` of the Python example, and the name of the model directory in `examples/robots`.

## Control Loop Pattern

All examples follow the same shape:

1. Initialize `RobotData` and `RobotController`.
2. Update the model state from the simulator state (`updateModel()` in C++, `update_model()` in Python).
3. Compute the desired command (`compute()`).
4. Send the command back to the simulator.

The examples with a manipulator start in the `Home` mode, so the manipulator moves to its home configuration as soon as the simulation starts. The `xls` example starts in the `Stop` mode.

The C++ and Python examples of a robot have the same modes, keys and gains. The duration of the QPIK motion is 3 s in C++ and 2 s in Python.
