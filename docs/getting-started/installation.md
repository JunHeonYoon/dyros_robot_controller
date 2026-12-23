# Installation

The library is built and used on Linux. `install.sh` targets Ubuntu (it uses `apt`) and is checked on Ubuntu 22.04.

## Dependencies

`install.sh` builds the following packages from source, at the versions pinned at the top of the script, into an isolated prefix `externals/install/<package>`.

| Package | Version | Purpose |
| --- | --- | --- |
| [Pinocchio](https://github.com/stack-of-tasks/pinocchio) | `v4.1.0` | Kinematics and dynamics |
| [coal](https://github.com/coal-library/coal) | `v3.0.4` | Distance computation between the collision geometries |
| [urdfdom](https://github.com/ros/urdfdom), [urdfdom_headers](https://github.com/ros/urdfdom_headers) | `6.0.0`, `3.0.0` | URDF parser; these versions read the `<capsule>` collision geometry |
| [OSQP](https://osqp.org/), [OSQP-Eigen](https://github.com/robotology/osqp-eigen) | `v1.0.0`, `v0.11.2` | QP solver |
| [qpOASES](https://github.com/coin-or/qpOASES) | `9e40af7d` | QP solver |
| [DAQP](https://github.com/darnstrom/daqp) | `v0.10.0` | QP solver (default) |
| [eigenpy](https://github.com/stack-of-tasks/eigenpy) | `v3.13.0` | Eigen ↔ NumPy conversion of the Python bindings |

These packages are linked statically into the library and hidden, so they do not collide with other copies on the machine (for example those of ROS). The system copies of them cannot be used instead.

The following are taken from the system. `./install.sh --install-system-deps` installs the missing ones with `sudo apt-get install`.

```text
build-essential cmake git pkg-config libeigen3-dev
libboost-dev libboost-filesystem-dev libboost-serialization-dev libboost-system-dev libboost-python-dev
libtinyxml2-dev libconsole-bridge-dev libassimp-dev python3-dev python3-numpy
```

The Python package needs Python 3.10 or later.

## Install

```bash
git clone https://github.com/JunHeonYoon/dyros_robot_controller.git
cd dyros_robot_controller
./install.sh --install-system-deps
source ~/.bashrc
```

`install.sh`

1. builds the dependencies of the table into `externals/install/`,
2. builds the library and the Python bindings in `build/` and installs them into `install/`,
3. appends the [environment variables](#environment-variables) to `~/.bashrc` (lines that are already there are skipped).

| Option | Effect |
| --- | --- |
| `-j`, `--jobs N` | Number of parallel compile jobs |
| `--debug` | Build with `CMAKE_BUILD_TYPE=Debug` |
| `--clean` | Remove the build trees and the install prefixes first |
| `--force-clone` | Clone the sources of the dependencies again |
| `--skip-externals` | Build only this library |
| `--only-externals` | Build only the dependencies |
| `--no-bashrc` | Do not modify `~/.bashrc` |
| `--install-system-deps` | Install the missing system packages with `sudo apt-get install` |

The Python interpreter of the bindings is `python3`; set the environment variable `PYTHON_BIN` to use another one.

## Manual build

The dependencies have to exist first: run `./install.sh --only-externals`, or pass `-DDRC_EXTERNALS_DIR=<dir>` to point at an existing tree.

```bash
mkdir build && cd build
cmake -DCMAKE_INSTALL_PREFIX:PATH=<install-folder> ..
make
make install
```

## Environment variables

`install.sh` writes these lines to `~/.bashrc`; after a manual build add them yourself. `<X.Y>` is the version of the Python interpreter, for example `3.10`.

```bash
export dyros_robot_controller_DIR="<install-folder>"
export LD_LIBRARY_PATH="$dyros_robot_controller_DIR/lib:$LD_LIBRARY_PATH"
export PYTHONPATH="$dyros_robot_controller_DIR/lib/python<X.Y>/site-packages:$PYTHONPATH"
export CMAKE_PREFIX_PATH="$dyros_robot_controller_DIR:$CMAKE_PREFIX_PATH"
```

## Installed files

| Path under the install folder | Content |
| --- | --- |
| `lib/libdyros_robot_controller.so` | C++ library |
| `include/` | C++ headers |
| `lib/python<X.Y>/site-packages/drc` | Python package |
| `dyros_robot_controllerConfig.cmake`, `lib/cmake/dyros_robot_controller/` | CMake package for `find_package(dyros_robot_controller)` |

## Use

C++, in the `CMakeLists.txt` of your project:

```cmake
find_package(dyros_robot_controller REQUIRED)
target_link_libraries(<your-target> PRIVATE dyros_robot_controller::dyros_robot_controller)
```

Python:

```python
import drc
from drc.manipulator import RobotData, RobotController
```
