# Build and Run

The commands of this page start from the repository root.

## Build the Library

See [Installation](installation.md). After a change of the source, build and install only this library again with

```bash
./install.sh --skip-externals --no-bashrc
```

## Build the C++ Examples

The C++ examples need, in addition to the installed library,

- MuJoCo built from source and installed, so that CMake finds it with `find_package(mujoco)` (the `pip` package is not enough),
- OpenGL and `libtinyxml2-dev`,
- network access at the first configuration: `lodepng`, and `glfw` if it is not installed, are fetched from GitHub.

```bash
git clone https://github.com/google-deepmind/mujoco.git
cd mujoco
mkdir build && cd build
cmake ..
cmake --build .
sudo cmake --install .
```

```bash
cd examples/C++
mkdir -p build && cd build
cmake ..
cmake --build . -j
```

## Run the C++ Examples

```bash
cd examples/C++/build
./dyros_robot_controller_example fr3   # or xls, fr3_xls, fr3_pcv, dual_fr3_husky
```

Without an argument the example runs `fr3`. The control mode is selected with the number keys in the terminal that started the example.

## Run the Python Examples

The Python examples need the `mujoco` and `pynput` packages.

```bash
python3 -m pip install mujoco pynput
cd examples/python
python3 dyros_robot_controller_example.py --robot_name fr3   # or xls, fr3_xls, fr3_pcv, dual_fr3_husky
```

The control mode is selected with the number keys. The Python examples listen to the keyboard globally, so the keys act whichever window has the focus.

## Build the Documentation Site

```bash
python3 -m pip install -r docs/requirements.txt
mkdocs build --strict
```

## Serve the Documentation Locally

```bash
mkdocs serve
```

Open the URL printed by MkDocs.
