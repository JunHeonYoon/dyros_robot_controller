# Dyros Robot Controller

**Dyros Robot Controller** is a versatile C++ control library that implements control algorithms for various types of robots, including mobile robots, manipulators, and mobile manipulators.  
It is designed to work seamlessly in both simulation and real-robot environments, enabling rapid development and testing of advanced control strategies.
Documentation of the **Dyros Robot Controller** is available [here](https://junheonyoon.github.io/dyros_robot_controller/).

---

## Key Features
| ClearPath Husky                     | Summit XLS                      |DYROS PCV                    |
| ----------------------------------- | ------------------------------- |---------------------------- |
| ![husky_model](imgs/husky.gif)      | ![xls_model](imgs/xls.gif)      |![pcv_model](imgs/pcv.gif)   |

| Franka FR3                     | Universal Robots 5e             |
| ------------------------------ | ------------------------------- |
| ![fr3_model](imgs/fr3.gif)     | ![xls_model](imgs/ur5.gif)      | 

| Husky FR3                              | XLS FR3                             | PCV FR3                             |
| -------------------------------------- | ----------------------------------- | ----------------------------------- |
| ![fr3_husky_model](imgs/fr3_husky.gif) | ![fr3_xls_model](imgs/fr3_xls.gif)  | ![fr3_pcv_model](imgs/fr3_pcv.gif)  | 

| Dual FR3                             | Husky Dual FR3                                   |
| ------------------------------------ | ------------------------------------------------ |
| ![dual_fr3_model](imgs/dual_fr3.gif) | ![dual_fr3_husky_model](imgs/dual_fr3_husky.gif) | 

- **Mobile Robots**
  - Supports differential drive, mecanum, and caster wheel configurations  
  - Provides kinematics-based Forward/Inverse Kinematics  

- **Manipulators**
  - Joint-space position, velocity, and torque control  
  - Task-space control using Jacobian-based CLIK (Closed-loop Inverse Kinematics)  
  - Dynamic control using OSF (Operational Space Formulation)  
  - QP-based controllers that handle constraints (joint limits, velocity, collision avoidance, etc.)  
  - NRIC (nonlinear robust internal-loop compensator)
  - Backup CBF safety filter on the inverse dynamics QP (multi-rate and single-rate)

- **Mobile Manipulators**
  - Whole-body velocity-based and torque-based controllers (QP and hierarchical QP)  
  - NRIC (nonlinear robust internal-loop compensator) of the arms
  - Backup CBF safety filter

- **Simulation and Real-World Integration**
  - Validated in simulation with:  
    - Mobile robots: ClearPath Husky, Summit XL, 4-wheel powered caster vehicle  
    - Manipulators: Franka FR3, UR5  
    - Mobile manipulators: Husky-FR3, XLS-FR3, PCV-FR3, Husky-Dual-FR3
  - Real robot integration in progress  

---

## Dependencies

Built from source by `install.sh` into an isolated prefix, at the versions pinned
at the top of that script:

| Dependency | Version | Purpose |
| ---------- | ------- | ------- |
| [Pinocchio](https://github.com/stack-of-tasks/pinocchio) | `v4.1.0` | kinematics and dynamics computation |
| [coal](https://github.com/coal-library/coal) | `v3.0.4` | collision/distance backend required by Pinocchio's geometry API |
| [urdfdom](https://github.com/ros/urdfdom), [urdfdom_headers](https://github.com/ros/urdfdom_headers) | `6.0.0`, `3.0.0` | URDF parser; these versions read the `<capsule>` collision geometry |
| [OSQP](https://osqp.org/) | `v1.0.0` | Quadratic Programming solver |
| [OSQP-Eigen](https://github.com/robotology/osqp-eigen) | `v0.11.2` | Eigen interface to OSQP |
| [qpOASES](https://github.com/coin-or/qpOASES) | `9e40af7d` | active-set Quadratic Programming solver |
| [DAQP](https://github.com/darnstrom/daqp) | `v0.10.0` | dual active-set Quadratic Programming solver (default) |
| [eigenpy](https://github.com/stack-of-tasks/eigenpy) | `v3.13.0` | Eigen ↔ NumPy conversions for the Python bindings |

Taken from the system:

- [Eigen3](https://eigen.tuxfamily.org/), Boost (incl. Boost.Python), NumPy  
- TinyXML2, console_bridge, Assimp  

---
## Installation

### Automated (recommended)

```bash
git clone https://github.com/JunHeonYoon/dyros_robot_controller.git
cd dyros_robot_controller
./install.sh --install-system-deps
source ~/.bashrc
```

`install.sh` builds every pinned third-party dependency into its own private
prefix under `externals/install/<pkg>`, so no already-installed copy (e.g. the robotpkg tree under `/opt/openrobots`) is
shadowed or overwritten. With `--install-system-deps` it installs the missing
system packages with `sudo apt-get install`. It then builds this project into `build/`, installs it
into `install/`, and appends the required exports to `~/.bashrc` — skipping any
line that is already there.

Dependency versions are pinned at the top of `install.sh`. Run `./install.sh --help`
for the available options (`--jobs`, `--clean`, `--skip-externals`, `--no-bashrc`, …).

### Manual

```bash
mkdir build && cd build
cmake -DCMAKE_INSTALL_PREFIX:PATH=<custom-folder> ../
make
make install
```

This needs the isolated dependency tree to exist already — run `./install.sh
--only-externals` first, or pass `-DDRC_EXTERNALS_DIR=<dir>` to point at a tree
somewhere else. There is no option to build against the system copies of
Pinocchio / OSQP-Eigen / qpOASES / DAQP / eigenpy instead: they are linked in
statically and hidden, which a system shared library cannot be (see
[Isolation from other builds of the dependencies](#isolation-from-other-builds-of-the-dependencies)).

Add to `~/.bashrc`:

```bash
export dyros_robot_controller_DIR="<custom-folder>"
export LD_LIBRARY_PATH="$dyros_robot_controller_DIR/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$dyros_robot_controller_DIR/lib/python<X.Y>/site-packages:$PYTHONPATH"
export CMAKE_PREFIX_PATH="$dyros_robot_controller_DIR:$CMAKE_PREFIX_PATH"
```

`<X.Y>` is the version of the Python interpreter, for example `3.10`. That is the whole environment — nothing from `externals/` belongs on any of
these paths.

### Isolation from other builds of the dependencies

Pinocchio, coal, urdfdom, OSQP, osqp-eigen, qpOASES, DAQP and eigenpy are **private** to this
library: each is built into `externals/install/<pkg>` as a static archive, linked
into `libdyros_robot_controller.so` (eigenpy into the Python module), and hidden
by a linker version script. None of them appears in the installed headers, in
`dyros_robot_controllerConfig.cmake`, or as a `DT_NEEDED` entry of anything that
links this library.

So a project using `dyros_robot_controller` can use whatever versions of these
libraries it likes — the ones ROS ships, the robotpkg tree under
`/opt/openrobots`, its own build — without the two colliding, and without
needing an `LD_LIBRARY_PATH`, `PYTHONPATH` or `CMAKE_PREFIX_PATH` entry for
this library's copies. `import eigenpy` and `import pinocchio` in the same
Python process resolve to the user's own installs, as they should.

Consumers see exactly two dependencies, both genuinely public: **Eigen3**, whose
types are all over the API, and **Threads**.

## Applications

`dyros_robot_controller` serves as a foundation for research and development in robot control, supporting:  

- Mobile robot kinematic control  
- Advanced manipulator control strategies  
- Whole-body control for mobile manipulators

## Examples

In the [examples](examples) directory, we provide some basic examples of using dyros robot controller in Python and C++.
It enables fast prototyping of novel controllers and facilitates seamless integration between simulation and real-world robotics platforms.  

---

## Authors and Affiliation

- Yoon Junheon, Dynamic Robotic Systems Laboratory (DYROS), Seoul National University

## License

Copyright 2026 Electronics and Telecommunications Research Institute (ETRI).

This project was developed by Yoon Junheon at the Dynamic Robotic Systems
Laboratory (DYROS), Seoul National University, under a research agreement with
ETRI.

This project is licensed under the Apache License, Version 2.0. See [LICENSE](LICENSE).
