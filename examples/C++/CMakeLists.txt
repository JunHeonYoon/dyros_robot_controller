# Copyright 2026 Electronics and Telecommunications Research Institute (ETRI)
#
# Developed by Yoon Junheon at the Dynamic Robotic Systems Laboratory (DYROS),
# Seoul National University, under a research agreement with ETRI.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

cmake_minimum_required(VERSION 3.16)
project(dyros_robot_controller_example)

# Build profile & OpenGL policy (kept as-is)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_POLICY_DEFAULT_CMP0072 NEW)

# Robot resource root (URDF/SRDF/meshes) for your controller code
add_definitions(-DROBOTS_DIRECTORY="${CMAKE_SOURCE_DIR}/../robots")

# Local public headers (for your controller/example code)
include_directories(include)

# =========================================================
# dyros_robot_controller — HOW TO USE IN CMAKE
# ---------------------------------------------------------
#  - This is the only required integration step at CMake level:
#      find_package(dyros_robot_controller REQUIRED)
#      target_link_libraries(... dyros_robot_controller::dyros_robot_controller)
#  - Your sources (controller & example) call RobotData/RobotController APIs.
# =========================================================
find_package(dyros_robot_controller REQUIRED)

# The executable entry point is kept explicit; helpers are attached below.
add_executable(${PROJECT_NAME}
  src/main.cpp
)

# Your control/example sources that use dyros_robot_controller
target_sources(${PROJECT_NAME} PRIVATE
  src/fr3_controller.cpp
  src/xls_controller.cpp
  src/fr3_xls_controller.cpp
  src/fr3_pcv_controller.cpp
  src/dual_fr3_husky_controller.cpp
)

# Link the dyros controller (PRIMARY dependency)
target_link_libraries(${PROJECT_NAME} PUBLIC
  dyros_robot_controller::dyros_robot_controller
)

# ---------------------------------------------------------
# TinyXML2 must be linked here, ahead of MuJoCo.
# ---------------------------------------------------------
#
# --no-as-needed is required: this executable never calls TinyXML2 itself, so
# the linker would otherwise drop the DT_NEEDED entry and the fix with it.
find_package(tinyxml2 QUIET)
if(tinyxml2_FOUND)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    target_link_libraries(${PROJECT_NAME} PRIVATE
      -Wl,--no-as-needed tinyxml2::tinyxml2 -Wl,--as-needed)
  else()
    target_link_libraries(${PROJECT_NAME} PRIVATE tinyxml2::tinyxml2)
  endif()
else()
  message(WARNING
    "tinyxml2 development package not found. The example may crash while "
    "parsing a URDF because MuJoCo's bundled TinyXML2 will be used instead. "
    "Install it (e.g. 'sudo apt install libtinyxml2-dev').")
endif()

# =========================================================
#  MuJoCo - checking for controller
# ---------------------------------------------------------
#  - This section wires a viewer to step and render the sim.
#  - If you replace MuJoCo with real hardware or another sim, keep the dyros part unchanged.
# =========================================================
include(FetchContent)

set(MUJOCO_DEP_VERSION_lodepng
    b4ed2cd7ecf61d29076169b49199371456d4f90b
    CACHE STRING "Version of `lodepng` to be fetched."
)

# Wrap lodepng (non-CMake project) as a tiny static lib
if (NOT TARGET lodepng)
  FetchContent_Declare(
    lodepng
    GIT_REPOSITORY https://github.com/lvandeve/lodepng.git
    GIT_TAG        ${MUJOCO_DEP_VERSION_lodepng}
  )
  FetchContent_GetProperties(lodepng)
  if (NOT lodepng_POPULATED)
    FetchContent_Populate(lodepng)
    add_library(lodepng OBJECT
      ${lodepng_SOURCE_DIR}/lodepng.h
      ${lodepng_SOURCE_DIR}/lodepng.cpp
    )
    target_include_directories(lodepng PUBLIC ${lodepng_SOURCE_DIR})
    target_compile_options(lodepng PRIVATE ${MUJOCO_MACOS_COMPILE_OPTIONS})
    set_target_properties(lodepng PROPERTIES POSITION_INDEPENDENT_CODE ON)
    target_link_options(lodepng    PRIVATE ${MUJOCO_MACOS_LINK_OPTIONS})
  endif ()
endif ()

# MuJoCo stack
set(OpenGL_GL_PREFERENCE GLVND)
find_package(mujoco REQUIRED)
find_package(Threads REQUIRED)
find_package(glfw3 QUIET)
if(NOT glfw3_FOUND)
    include(FetchContent)
    FetchContent_Declare(
        glfw
        GIT_REPOSITORY https://github.com/glfw/glfw.git
        GIT_TAG        3.4
    )
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
    FetchContent_MakeAvailable(glfw)
endif()

set(SIMULATE_SRCDIR "${CMAKE_CURRENT_SOURCE_DIR}/src/simulate")

add_library(mujoco_simulate STATIC
    ${SIMULATE_SRCDIR}/simulate.cc
    ${SIMULATE_SRCDIR}/platform_ui_adapter.cc
    ${SIMULATE_SRCDIR}/glfw_dispatch.cc
    ${SIMULATE_SRCDIR}/glfw_adapter.cc
)
set_target_properties(mujoco_simulate PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(mujoco_simulate PUBLIC
    $<BUILD_INTERFACE:${SIMULATE_SRCDIR}>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(mujoco_simulate PUBLIC
    mujoco::mujoco
    glfw
    OpenGL::GL
)

target_sources(mujoco_simulate PRIVATE $<TARGET_OBJECTS:lodepng>)
target_include_directories(mujoco_simulate PRIVATE ${lodepng_SOURCE_DIR})

# Link the viewer stack as PRIVATE (implementation detail)
target_link_libraries(${PROJECT_NAME} PRIVATE
  mujoco::mujoco
  Threads::Threads
  mujoco_simulate
)